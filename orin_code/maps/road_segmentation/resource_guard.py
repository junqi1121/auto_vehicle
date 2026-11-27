"""Cooperative resource limits for offline processing on a shared Jetson.

Create the guard before importing numerical libraries when possible. Limits
apply only to this process and its children; no ROS node or system setting is
changed. /proc may expose only aggregate host counters while hiding the host's
processes. These checks cannot establish localization/planner latency or give
a hard real-time guarantee. Keep processing batches short and checkpoints
frequent: this guard cannot interrupt a long native-library call.
"""

from __future__ import annotations

import logging
import math
import os
import shutil
import signal
import subprocess
import sys
import threading
import time
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Dict, Mapping, Optional, Tuple, Union


_GIB = 1024 ** 3


class GuardStopped(RuntimeError):
    """The user requested that this offline process stop at a safe boundary."""

    def __init__(self, signum: Optional[int] = None) -> None:
        self.signum = signum
        super().__init__("offline processing stopped" +
                         (f" by signal {signum}" if signum else ""))


class GuardResourceExceeded(RuntimeError):
    """This process exceeded its own resident-memory budget and must exit."""


class GuardUnavailable(RuntimeError):
    """A mandatory resource measurement is unavailable; do not start work."""


@dataclass(frozen=True)
class GuardConfig:
    cpu_threads: int = 2
    mem_available_min_gb: float = 16.0
    self_rss_max_gb: float = 4.0
    host_cpu_busy_max: float = 0.70
    duty_cycle: float = 0.5

    def __post_init__(self) -> None:
        if isinstance(self.cpu_threads, bool) or not isinstance(self.cpu_threads, int):
            raise ValueError("cpu_threads must be an integer")
        if self.cpu_threads < 1:
            raise ValueError("cpu_threads must be at least 1")
        for name in ("mem_available_min_gb", "self_rss_max_gb",
                     "host_cpu_busy_max", "duty_cycle"):
            if not math.isfinite(getattr(self, name)):
                raise ValueError(f"{name} must be finite")
        if self.mem_available_min_gb < 0 or self.self_rss_max_gb <= 0:
            raise ValueError("memory thresholds must be nonnegative/positive")
        if not 0 < self.host_cpu_busy_max <= 1:
            raise ValueError("host_cpu_busy_max must be in (0, 1]")
        if not 0 < self.duty_cycle <= 1:
            raise ValueError("duty_cycle must be in (0, 1]")


@dataclass(frozen=True)
class ResourceSnapshot:
    mem_available_gb: float
    self_rss_gb: float
    host_cpu_busy: float
    gpu_load: Optional[float]

    def to_dict(self) -> Dict[str, Optional[float]]:
        return asdict(self)


class ResourceGuard:
    """Yield between batches when shared resources are busy.

    Usage::

        with ResourceGuard() as guard:
            guard.wait_if_busy()
            for batch in batches:
                guard.check_stop()
                started = time.monotonic()
                process(batch)
                guard.checkpoint(time.monotonic() - started)

    ``*_gb`` thresholds are in GiB. ``host_cpu_busy`` and optional ``gpu_load``
    are fractions in [0, 1]. GPU use is only reported, never initiated here.
    A memory limit breach raises GuardResourceExceeded; the caller should
    release batch data and exit. Signals raise GuardStopped at a checkpoint.
    """

    def __init__(
        self,
        config: Optional[Union[GuardConfig, Mapping[str, object]]] = None,
        logger: Optional[logging.Logger] = None,
    ) -> None:
        if config is None:
            self.config = GuardConfig()
        elif isinstance(config, GuardConfig):
            self.config = config
        else:
            self.config = GuardConfig(**dict(config))
        self.log = logger or logging.getLogger(__name__)
        self._stop = threading.Event()
        self._signal: Optional[int] = None
        self._previous_handlers: Dict[int, object] = {}
        self._last_log = float("-inf")
        self._cpu_previous: Optional[Tuple[int, int]] = None
        self._cpu_sample_time: Optional[float] = None
        self._last_successful_usage: Optional[Dict[str, Optional[float]]] = None
        self._last_successful_check_time: Optional[float] = None
        self._closed = False
        self._install_signal_handlers()
        self._limit_own_process()
        self.log.info(
            "Offline guard: threads=%d, nice=19, min available=%.1f GiB, "
            "max own RSS=%.1f GiB, CPU threshold=%.0f%%, duty cycle=%.0f%%. "
            "Host process visibility and planner real-time latency are not verified.",
            self.config.cpu_threads, self.config.mem_available_min_gb,
            self.config.self_rss_max_gb, self.config.host_cpu_busy_max * 100,
            self.config.duty_cycle * 100,
        )

    def _install_signal_handlers(self) -> None:
        if threading.current_thread() is not threading.main_thread():
            self.log.warning("Create ResourceGuard on the main thread for signal handling")
            return
        for signum in (signal.SIGINT, signal.SIGTERM):
            self._previous_handlers[signum] = signal.getsignal(signum)
            signal.signal(signum, self._handle_signal)

    def _handle_signal(self, signum: int, _frame: object) -> None:
        self._signal = signum
        self._stop.set()

    def _limit_own_process(self) -> None:
        threads = str(self.config.cpu_threads)
        for name in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS",
                     "NUMEXPR_NUM_THREADS", "VECLIB_MAXIMUM_THREADS",
                     "BLIS_NUM_THREADS"):
            os.environ[name] = threads
        os.environ["OMP_DYNAMIC"] = "FALSE"
        try:
            current_nice = os.getpriority(os.PRIO_PROCESS, 0)
            if current_nice < 19:
                os.nice(19 - current_nice)
        except (AttributeError, OSError) as exc:
            self.log.warning("Unable to lower this process's CPU priority: %s", exc)

        torch = sys.modules.get("torch")
        if torch is not None:
            try:
                torch.set_num_threads(self.config.cpu_threads)
                torch.set_num_interop_threads(1)
            except (AttributeError, RuntimeError) as exc:
                self.log.warning("Unable to set all already-loaded torch thread limits: %s", exc)
        ionice = shutil.which("ionice")
        if ionice:
            try:
                result = subprocess.run(
                    [ionice, "-c", "3", "-p", str(os.getpid())],
                    capture_output=True, text=True, timeout=2, check=False,
                )
                if result.returncode:
                    self.log.warning("Unable to set own idle I/O priority: %s",
                                     result.stderr.strip())
            except (OSError, subprocess.TimeoutExpired) as exc:
                self.log.warning("Unable to set own idle I/O priority: %s", exc)
        else:
            self.log.info("ionice is unavailable; CPU and cooperative limits remain active")

    @staticmethod
    def _read_kib_field(path: str, key: str) -> int:
        try:
            with open(path, "r", encoding="ascii") as stream:
                for line in stream:
                    fields = line.split()
                    if fields and fields[0] == key + ":":
                        return int(fields[1]) * 1024
        except (OSError, ValueError, IndexError) as exc:
            raise GuardUnavailable(f"cannot read {key} from {path}: {exc}") from exc
        raise GuardUnavailable(f"{key} is absent from {path}")

    @staticmethod
    def _read_cpu_counters() -> Tuple[int, int]:
        try:
            with open("/proc/stat", "r", encoding="ascii") as stream:
                fields = stream.readline().split()
            if not fields or fields[0] != "cpu" or len(fields) < 6:
                raise ValueError("aggregate CPU counters are missing")
            values = [int(value) for value in fields[1:9]]
            # guest and guest_nice are already included in user/nice.
            return sum(values), values[3] + values[4]
        except (OSError, ValueError, IndexError) as exc:
            raise GuardUnavailable(f"cannot read aggregate CPU counters: {exc}") from exc

    @staticmethod
    def _read_gpu_load() -> Optional[float]:
        try:
            raw = float(Path("/sys/devices/gpu.0/load").read_text(encoding="ascii").strip())
            return max(0.0, min(1.0, raw / 1000.0)) if math.isfinite(raw) else None
        except (OSError, ValueError):
            return None

    def check_stop(self) -> None:
        if self._stop.is_set():
            raise GuardStopped(self._signal)

    def request_stop(self) -> None:
        """Request cooperative shutdown of this guard's caller only."""
        self._stop.set()

    def _sleep(self, seconds: float, reason: Optional[str] = None) -> None:
        deadline = time.monotonic() + max(0.0, seconds)
        last_report = time.monotonic()
        while True:
            self.check_stop()
            now = time.monotonic()
            remaining = deadline - now
            if remaining <= 0:
                return
            if reason and now - last_report >= 30:
                self.log.info("Offline processing paused: %s; %.0f s remaining",
                              reason, remaining)
                last_report = now
            self._stop.wait(min(1.0, remaining))

    def snapshot(self) -> Dict[str, Optional[float]]:
        """Read resource usage; takes two CPU samples at least 0.25 s apart.

        This reports current usage without waiting for it to be acceptable.
        Subsequent calls reuse the previous CPU counter sample.
        """
        self.check_stop()
        if self._cpu_previous is None:
            self._cpu_previous = self._read_cpu_counters()
            self._cpu_sample_time = time.monotonic()
        assert self._cpu_sample_time is not None
        self._sleep(max(0.0, 0.25 - (time.monotonic() - self._cpu_sample_time)))
        current = self._read_cpu_counters()
        total = current[0] - self._cpu_previous[0]
        idle = current[1] - self._cpu_previous[1]
        self._cpu_previous = current
        self._cpu_sample_time = time.monotonic()
        if total <= 0 or idle < 0:
            raise GuardUnavailable("aggregate CPU counters did not advance consistently")
        cpu_busy = max(0.0, min(1.0, 1.0 - idle / total))
        return ResourceSnapshot(
            mem_available_gb=self._read_kib_field("/proc/meminfo", "MemAvailable") / _GIB,
            self_rss_gb=self._read_kib_field("/proc/self/status", "VmRSS") / _GIB,
            host_cpu_busy=cpu_busy,
            gpu_load=self._read_gpu_load(),
        ).to_dict()

    def wait_if_busy(self) -> Dict[str, Optional[float]]:
        """Always measure host resources, then wait in <=1 s intervals if busy."""
        # An explicit check never reuses cached data. Invalidate the cache first
        # so a failed/aborted measurement cannot leave a previous success usable.
        self._last_successful_usage = None
        self._last_successful_check_time = None
        waiting = False
        while True:
            usage = self.snapshot()
            if usage["self_rss_gb"] > self.config.self_rss_max_gb:
                raise GuardResourceExceeded(
                    f"own RSS {usage['self_rss_gb']:.2f} GiB exceeds "
                    f"{self.config.self_rss_max_gb:.2f} GiB; release data and exit"
                )
            reasons = []
            if usage["mem_available_gb"] < self.config.mem_available_min_gb:
                reasons.append(f"available RAM {usage['mem_available_gb']:.2f} GiB")
            if usage["host_cpu_busy"] > self.config.host_cpu_busy_max:
                reasons.append(f"host CPU busy {usage['host_cpu_busy']:.0%}")
            if not reasons:
                if waiting:
                    self.log.info("Resources recovered; offline processing may resume")
                self.check_stop()
                self._last_successful_usage = dict(usage)
                self._last_successful_check_time = time.monotonic()
                return usage
            waiting = True
            now = time.monotonic()
            if now - self._last_log >= 30:
                self.log.info("Offline processing paused: %s; own RSS %.2f GiB",
                              "; ".join(reasons), usage["self_rss_gb"])
                self._last_log = now
            self._sleep(1.0)

    def checkpoint(self, batch_elapsed_s: float) -> Dict[str, Optional[float]]:
        """Yield after a batch to enforce the requested active-time fraction.

        Pass the batch's monotonic wall duration excluding earlier guard waits.
        This is cooperative duty cycling, not a kernel CPU or memory quota.
        Stop/RSS checks and duty-cycle sleeps happen every batch. A successful
        full host check is reused for less than 1 s to avoid imposing the CPU
        sampler's minimum 0.25 s window on every tiny batch.
        """
        if not math.isfinite(batch_elapsed_s) or batch_elapsed_s < 0:
            raise ValueError("batch_elapsed_s must be finite and nonnegative")
        self.check_stop()
        # Check the memory budget before entering the intentional idle period.
        own_rss = self._read_kib_field("/proc/self/status", "VmRSS") / _GIB
        if own_rss > self.config.self_rss_max_gb:
            raise GuardResourceExceeded(
                f"own RSS {own_rss:.2f} GiB exceeds "
                f"{self.config.self_rss_max_gb:.2f} GiB; release data and exit"
            )
        self._sleep(batch_elapsed_s * (1.0 / self.config.duty_cycle - 1.0),
                    reason="duty-cycle cooldown")
        self.check_stop()
        if self._last_successful_usage is not None and self._last_successful_check_time is not None:
            age = time.monotonic() - self._last_successful_check_time
            if 0.0 <= age < 1.0:
                usage = dict(self._last_successful_usage)
                usage["self_rss_gb"] = own_rss
                return usage
        return self.wait_if_busy()

    def close(self) -> None:
        """Restore previous signal handlers; resource limits remain conservative."""
        if self._closed:
            return
        if threading.current_thread() is threading.main_thread():
            for signum, handler in self._previous_handlers.items():
                if signal.getsignal(signum) == self._handle_signal:
                    signal.signal(signum, handler)
        self._closed = True

    def __enter__(self) -> "ResourceGuard":
        return self

    def __exit__(self, _exc_type: object, _exc: object, _tb: object) -> None:
        self.close()
