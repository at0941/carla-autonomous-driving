"""Overlap same-frame LiDAR processing with RGB-D inference; never reuse a result."""

import time
from concurrent.futures import ThreadPoolExecutor, TimeoutError

from obstacle_perception.fusion import SourceCorridorReport


class JoinedLidarSource:
    """One bounded in-flight sweep, joined before mandatory-source fusion.

    Original capture time bounds the wait. This grants no extra TTL; the shared
    cycle/watchdog still rejects late dispatch. Reset/close drain the worker so
    an earlier episode cannot mutate a new episode's source.
    """

    def __init__(self, source, *, budget_s, clock=time.monotonic):
        self.source, self.budget_s, self.clock = source, budget_s, clock
        self.source_id = source.source_id
        self.worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="lidar")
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

    def observe(self, sweep, **kwargs):
        if self.pending is not None and not self.pending[3].done():
            raise RuntimeError("Previous LiDAR work has not completed")
        future = self.worker.submit(self.source.observe, sweep, **kwargs)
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
            self.pending[3].result(timeout=remaining)
        except TimeoutError:
            return invalid("processing_deadline_expired")
        except Exception:
            self.source.reset(episode_id=frame.episode_id)
            return invalid("processing_failed")
        return self.source.report(frame)

    def close(self):
        self._drain()
        self.worker.shutdown(wait=True, cancel_futures=True)
