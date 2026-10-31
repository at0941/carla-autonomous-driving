"""Overlap LiDAR processing; consume only completed results from the current frame."""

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

    Pending work immediately yields UNKNOWN/HOLD without waiting. Original
    capture time still bounds usability. This grants no extra TTL; the shared
    cycle/watchdog still rejects late dispatch. Reset/close drain the worker so
    an earlier episode cannot mutate a new episode's source.
    """

    def __init__(self, source, *, budget_s, clock=time.monotonic, process=False, poll_s=0., dispatch_reserve_s=.02):
        self.source, self.budget_s, self.clock = source, budget_s, clock
        self.poll_s, self.dispatch_reserve_s = poll_s, dispatch_reserve_s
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
        self.last_reason = "not_queried"
        self.last_report_frame = None
        self.dropped = 0
        self.missing = None

    def _drain(self):
        if self.pending is not None:
            try:
                self.pending[3].result()
            except Exception:
                pass
            self.pending = None

    def reset(self, *, episode_id):
        self._drain()
        self.missing = None
        self.source.reset(episode_id=episode_id)
        self.worker.submit(_reset_source, episode_id).result()

    def observe(self, sweep, **kwargs):
        if self.pending is not None and not self.pending[3].done():
            self.dropped += 1
            return False  # Bounded queue: current source will be UNKNOWN, not old data.
        future = self.worker.submit(_process_sweep, sweep, kwargs)
        self.pending = (sweep.episode_id, sweep.frame_id, sweep.sim_time_s, future)
        return True

    def mark_missing(self, frame, reason):
        """Invalidate one exact input without waiting for unrelated prior work."""
        self.missing = (frame.episode_id, frame.frame_id, frame.sim_time_s, reason)

    def report(self, frame):
        self.last_report_frame = frame.frame_id
        def invalid(reason):
            self.last_reason = reason
            return SourceCorridorReport(self.source_id, False, invalid_reason=reason)
        if self.missing is not None and self.missing[:3] == (
            frame.episode_id, frame.frame_id, frame.sim_time_s
        ):
            return invalid(self.missing[3])
        if self.pending is None or self.pending[:3] != (
            frame.episode_id, frame.frame_id, frame.sim_time_s
        ):
            return invalid("missing_exact_frame_work")
        remaining = frame.capture_started_monotonic_s + self.budget_s - self.dispatch_reserve_s - self.clock()
        if remaining <= 0:
            return invalid("processing_deadline_expired")
        if not self.pending[3].done() and self.poll_s <= 0:
            return invalid("processing_pending_hold")
        try:
            report = self.pending[3].result(timeout=min(self.poll_s, remaining))
        except TimeoutError:
            return invalid("processing_pending_hold")
        except Exception:
            self.reset(episode_id=frame.episode_id)
            return invalid("processing_failed")
        self.last_reason = report.invalid_reason or "current_result_ready"
        return report

    def close(self):
        self._drain()
        self.worker.shutdown(wait=True, cancel_futures=True)
