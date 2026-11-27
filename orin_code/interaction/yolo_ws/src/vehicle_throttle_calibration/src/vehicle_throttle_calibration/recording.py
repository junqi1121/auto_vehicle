"""Asynchronous recording and descriptive per-hold statistics; no driving logic."""
import math
import queue
import statistics
import threading
import time

import rosbag


class BagRecorder:
    def __init__(self, directory):
        self.directory = directory
        self.queue = queue.Queue(maxsize=20000)
        self.failed = threading.Event()
        self.error = ''
        self.closing = False
        self.active_path = directory/'performance.bag.active'
        self.bag = rosbag.Bag(str(self.active_path), 'w', compression=rosbag.Compression.LZ4)
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def put(self, topic, message, stamp):
        if self.closing or self.failed.is_set():
            return
        try:
            self.queue.put_nowait((topic, message, stamp))
        except queue.Full:
            self.error = 'Recording queue overflow'
            self.failed.set()

    def run(self):
        try:
            while True:
                item = self.queue.get()
                if item is None:
                    break
                if not self.failed.is_set():
                    self.bag.write(item[0], item[1], t=item[2],
                                   connection_header=getattr(item[1], '_connection_header', None))
        except Exception as error:
            self.error = str(error)
            self.failed.set()
        finally:
            try:
                self.bag.close()
                self.active_path.replace(self.directory/'performance.bag')
            except Exception as error:
                self.error = str(error)
                self.failed.set()

    def close(self):
        self.closing = True
        if self.thread.is_alive():
            # Drain the existing queue before finalizing and indexing the bag.
            deadline = time.monotonic()+15.0
            while self.thread.is_alive() and time.monotonic() < deadline:
                try:
                    self.queue.put(None, timeout=.1)
                    break
                except queue.Full:
                    continue
            self.thread.join(timeout=max(0.0, deadline-time.monotonic()))
        if self.thread.is_alive():
            self.error = 'Bag did not finish closing; preserve performance.bag.active'
            self.failed.set()


def window_statistics(rows):
    if len(rows) < 2:
        return None
    times = [r['monotonic'] for r in rows]
    speeds = [r['speed_mps'] for r in rows]
    duration = times[-1]-times[0]
    if duration <= 0:
        return None
    mt, mv = statistics.mean(times), statistics.mean(speeds)
    variance = sum((t-mt)**2 for t in times)
    slope = sum((t-mt)*(v-mv) for t, v in zip(times, speeds))/variance if variance else math.inf
    commands = [r['final_percent'] for r in rows if math.isfinite(r['final_percent'])]
    return dict(samples=len(rows), duration_seconds=duration,
        speed_mean_mps=mv, speed_median_mps=statistics.median(speeds),
        speed_std_mps=statistics.pstdev(speeds), speed_min_mps=min(speeds), speed_max_mps=max(speeds),
        speed_range_mps=max(speeds)-min(speeds), speed_slope_mps2=slope,
        command_mean_percent=statistics.mean(commands) if commands else None,
        ros_start=rows[0]['ros_time'], ros_end=rows[-1]['ros_time'])
