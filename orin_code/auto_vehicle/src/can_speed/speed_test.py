#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Simple CAN receiver for speed frames.
- Interface: SocketCAN (e.g., can0)
- Filter: standard ID (default 0x755)
- Speed field: data[byte_index] -> km/h (default byte_index=1)
"""

import sys
import signal
import argparse
import can
from datetime import datetime


def parse_args():
    p = argparse.ArgumentParser(
        description="Receive speed from CAN and print as km/h"
    )
    p.add_argument("--channel", "-c", default="can0",
                   help="SocketCAN interface (default: can0)")
    p.add_argument("--id", "-i", default="0x755",
                   help="Target CAN ID (hex str like 0x755, or int). Default: 0x755")
    p.add_argument("--byte-index", "-b", type=int, default=1,
                   help="Which data byte holds speed (0-7). Default: 1")
    p.add_argument("--timeout", "-t", type=float, default=0.5,
                   help="Receive timeout in seconds. Default: 0.5")
    p.add_argument("--extended", action="store_true",
                   help="Accept extended frames (29-bit). Default: off (std only)")
    p.add_argument("--scale", type=float, default=1.0,
                   help="Multiply factor for raw value (e.g. 0.5). Default: 1.0")
    p.add_argument("--offset", type=float, default=0.0,
                   help="Additive offset after scale. Default: 0.0")
    p.add_argument("--quiet", action="store_true",
                   help="Quiet mode: only print parsed speed lines.")
    return p.parse_args()


class GracefulKiller:
    """Handle Ctrl-C / SIGTERM to exit cleanly."""
    def __init__(self):
        self.running = True
        signal.signal(signal.SIGINT, self._stop)
        signal.signal(signal.SIGTERM, self._stop)

    def _stop(self, *_):
        self.running = False


def open_bus(channel: str):
    try:
        # python- ≥4.2: use interface=
        bus = can.interface.Bus(interface="socketcan", channel=channel)
        return bus
    except Exception as e:
        print(f"[ERR] Failed to open {channel}: {e}", file=sys.stderr)
        sys.exit(1)


def to_int_id(v):
    if isinstance(v, int):
        return v
    s = str(v).strip().lower()
    return int(s, 16) if s.startswith("0x") else int(s)


def main():
    args = parse_args()
    target_id = to_int_id(args.id)

    if not args.quiet:
        print(f'receivetest(py): device="{args.channel}"'
              f'  Only {"extended" if args.extended else "standard"} frames are accepted.'
              f'  timeout={args.timeout}s, filter=0x{target_id:X}, byte_index={args.byte_index}')

    if not (0 <= args.byte_index <= 7):
        print(f"[ERR] byte_index must be in [0, 7], got {args.byte_index}", file=sys.stderr)
        sys.exit(2)

    bus = open_bus(args.channel)

    # 设置过滤器：只收目标 ID；如果允许扩展帧，可把 extended=True
    bus.set_filters([{
        "can_id": target_id,
        "can_mask": 0x1FFFFFFF if args.extended else 0x7FF,
        "extended": bool(args.extended)
    }])

    killer = GracefulKiller()

    while killer.running:
        try:
            msg = bus.recv(timeout=args.timeout)
        except can.CanOperationError as e:
            # 常见于接口未 up：ip link set can0 type can bitrate 500000 && ip link set can0 up
            if not args.quiet:
                print(f"[WARN] {e}. Did you run: sudo ip link set {args.channel} type can bitrate 500000 && sudo ip link set {args.channel} up ?", file=sys.stderr)
            continue

        if msg is None:
            # 超时无数据
            continue

        # 帧类型与 ID 校验
        if (not args.extended and msg.is_extended_id) or (args.extended and not msg.is_extended_id):
            continue
        if msg.arbitration_id != target_id:
            continue

        # 数据长度校验
        if msg.dlc <= args.byte_index:
            if not args.quiet:
                print(f"[WARN] ID=0x{msg.arbitration_id:03X} DLC={msg.dlc} <= byte_index({args.byte_index}), skip.")
            continue

        raw = msg.data[args.byte_index]
        speed = raw * args.scale + args.offset

        ts = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        # 和你原始输出保持接近
        print(f"{ts}  ID=0x{msg.arbitration_id:03X} [{'EXT' if msg.is_extended_id else 'STD'}]  "
              f"byte{args.byte_index}(raw)=0x{raw:02X}  speed={speed:.3f} km/h")

    try:
        bus.shutdown()
    except Exception:
        pass


if __name__ == "__main__":
    main()

