"""Mandatory fusion cannot consume mismatched, failed or late worker output."""

import time
from types import SimpleNamespace

from autonomy.joined_lidar import JoinedLidarSource
from obstacle_perception.fusion import SourceCorridorReport


class Source:
    source_id = "lidar"
    def reset(self, **kwargs):
        self.value = None
    def observe(self, sweep, **kwargs):
        self.value = sweep.frame_id
    def report(self, frame):
        assert self.value == frame.frame_id
        return SourceCorridorReport("lidar", True, 10., 10., False)


def frame(index=1):
    return SimpleNamespace(episode_id="e", frame_id=index, sim_time_s=index*.05,
                           capture_started_monotonic_s=time.monotonic())


def test_same_frame_is_joined_and_no_other_frame_can_reuse_it():
    source = JoinedLidarSource(Source(), budget_s=.1)
    try:
        source.reset(episode_id="e")
        f=frame()
        source.observe(f)
        source.pending[3].result(timeout=2)
        assert source.report(f).valid
        assert not source.report(frame(2)).valid
    finally:
        source.close()


def test_expired_capture_is_never_reported_valid():
    source = JoinedLidarSource(Source(), budget_s=.1)
    try:
        source.reset(episode_id="e")
        f = frame()
        source.observe(f)
        f.capture_started_monotonic_s -= 1
        assert not source.report(f).valid
        source.reset(episode_id="new")
        assert source.pending is None and source.source.value is None
    finally:
        source.close()


def test_worker_failure_is_invalid_not_previous_valid_report():
    class Broken(Source):
        def observe(self, *args, **kwargs):
            raise RuntimeError("processor failed")
    source=JoinedLidarSource(Broken(), budget_s=.1)
    try:
        source.reset(episode_id="e")
        f = frame()
        source.observe(f)
        assert not source.report(f).valid
    finally:
        source.close()


def test_spawned_worker_matches_serial_source_across_frames():
    from autonomy.lidar_fusion import LidarCorridorSource
    from obstacle_perception.lidar_synthetic import Scene, SceneBox, synthetic_sweep
    from planning.corridor import RouteGeometry
    route = RouteGeometry(((0,0),(60,0)))
    serial = LidarCorridorSource(route)
    parallel = JoinedLidarSource(LidarCorridorSource(route), budget_s=1., process=True)
    try:
        serial.reset(episode_id="e")
        parallel.reset(episode_id="e")
        for i in range(3):
            sweep = synthetic_sweep(Scene(boxes=(SceneBox(14,0,4,2,1.5),)),
                episode_id="e", frame_id=i, sim_time_s=i*.05)
            serial.observe(sweep)
            f = frame(i)
            parallel.observe(sweep)
            parallel.pending[3].result(timeout=2)
            assert parallel.report(f) == serial.report(f)
    finally:
        parallel.close()


def test_pending_processor_returns_hold_without_waiting_or_queueing():
    import threading
    entered, release = threading.Event(), threading.Event()
    class Slow(Source):
        def observe(self, sweep, **kwargs):
            entered.set()
            assert release.wait(2)
            super().observe(sweep, **kwargs)
    source = JoinedLidarSource(Slow(), budget_s=.1)
    try:
        source.reset(episode_id="e")
        f = frame()
        source.observe(f)
        assert entered.wait(2)
        assert source.report(f).invalid_reason == "processing_pending_hold"
        assert source.observe(frame(2)) is False
        assert not source.report(frame(2)).valid
        assert source.dropped == 1
        assert source.pending[1] == 1
    finally:
        release.set()
        source.close()


def test_missing_input_cannot_reuse_completed_valid_output():
    source = JoinedLidarSource(Source(), budget_s=.1)
    try:
        source.reset(episode_id="e")
        f = frame()
        source.observe(f)
        source.pending[3].result(timeout=2)
        assert source.report(f).valid
        source.mark_missing(f, "sensor_missing")
        assert source.report(f).invalid_reason == "sensor_missing"
        assert not source.report(frame(2)).valid
        source.reset(episode_id="new")
        assert source.missing is None
    finally:
        source.close()
