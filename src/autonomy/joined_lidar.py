"""Overlap same-frame LiDAR processing with RGB-D inference; never reuse a result."""

import multiprocessing
import threading
import time
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor, TimeoutError
from types import SimpleNamespace

from obstacle_perception.fusion import SourceCorridorReport

_worker = threading.local()


def _initialize_source(source):
    _worker.source = source


def _reset_source(episode_id):
    _worker.source.reset(episode_id=episode_id)


def _process_sweep(sweep, kwargs):
    _worker.source.observe(sweep, **kwargs)
    frame = SimpleNamespace(episode_id=sweep.episode_id, frame_id=sweep.frame_id,
                            sim_time_s=sweep.sim_time_s)
    return _worker.source.report(frame)


class JoinedLidarSource:
    """One bounded in-flight sweep, joined before mandatory-source fusion.

    Original capture time bounds the wait. This grants no extra TTL; the shared
    cycle/watchdog still rejects late dispatch. Reset/close drain the worker so
    an earlier episode cannot mutate a new episode's source.
    """

    def __init__(self, source, *, budget_s, clock=time.monotonic, process=False):
        self.source, self.budget_s, self.clock = source, budget_s, clock
        self.source_id = source.source_id
        if process:
            # Spawn a CPU-only worker; never fork a live CUDA/CARLA process.
            self.worker = ProcessPoolExecutor(max_workers=1,
                mp_context=multiprocessing.get_context("spawn"),
                initializer=_initialize_source, initargs=(source,))
        else:
            self.worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="lidar",
                initializer=_initialize_source, initargs=(source,))
        self.pending = None

    def _drain(self):
        if self.pending is not None:
            try:
                self.pending[3].result()
            except Exception:
                pass
            self.pending = None

    def reset(self, *, episode_id):
        self._drain()
        self.source.reset(episode_id=episode_id)
        self.worker.submit(_reset_source, episode_id).result()

    def observe(self, sweep, **kwargs):
        if self.pending is not None and not self.pending[3].done():
            raise RuntimeError("Previous LiDAR work has not completed")
        future = self.worker.submit(_process_sweep, sweep, kwargs)
        self.pending = (sweep.episode_id, sweep.frame_id, sweep.sim_time_s, future)

    def report(self, frame):
        def invalid(reason):
            return SourceCorridorReport(self.source_id, False, invalid_reason=reason)
        if self.pending is None or self.pending[:3] != (
            frame.episode_id, frame.frame_id, frame.sim_time_s
        ):
            return invalid("missing_exact_frame_work")
        remaining = frame.capture_started_monotonic_s + self.budget_s - self.clock()
        if remaining <= 0:
            return invalid("processing_deadline_expired")
        try:
            report = self.pending[3].result(timeout=remaining)
        except TimeoutError:
            return invalid("processing_deadline_expired")
        except Exception:
            self.reset(episode_id=frame.episode_id)
            return invalid("processing_failed")
        return report

    def close(self):
        self._drain()
        self.worker.shutdown(wait=True, cancel_futures=True)
