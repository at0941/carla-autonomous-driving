"""A missing or failed current LiDAR input cannot retain an earlier valid report."""
# ruff: noqa: TID251 -- adapter boundary test

from types import SimpleNamespace

from carla_adapter.rgbd_control_loop import LidarFrameInput


def test_failed_sensor_resets_source_and_records_reason():
    events, resets = [], []
    def read(frame, timeout_s):
        raise TimeoutError("missing exact frame")
    source = SimpleNamespace(reset=lambda **kw: resets.append(kw))
    adapter = LidarFrameInput(SimpleNamespace(read=read), source,
                              SimpleNamespace(write=events.append), timeout_s=.1,
                              pose_provider=lambda frame: (None, 0.))
    adapter(SimpleNamespace(frame_id=5, episode_id="e"))
    assert resets == [dict(episode_id="e")]
    assert events[0]["event"] == "lidar_input_invalid"
    assert "TimeoutError" in events[0]["error"]


def test_bounded_missing_input_does_not_drain_prior_worker_or_extend_cutoff():
    events, missing, waits = [], [], []
    def read(frame, timeout_s):
        waits.append(timeout_s)
        raise TimeoutError("current sweep late")
    def unexpected_reset(**kwargs):
        raise AssertionError("must not drain a prior worker in the critical path")
    source = SimpleNamespace(reset=unexpected_reset,
                             mark_missing=lambda frame, reason: missing.append((frame.frame_id, reason)))
    adapter = LidarFrameInput(SimpleNamespace(read=read), source,
        SimpleNamespace(write=events.append), timeout_s=.5,
        pose_provider=lambda frame: (None, 0.), join_budget_s=.06, clock=lambda: 1.05)
    frame = SimpleNamespace(frame_id=5, episode_id="e", capture_started_monotonic_s=1.)
    adapter(frame)
    assert len(waits) == 1 and 0 < waits[0] <= .011
    assert missing == [(5, "capture_missing_before_join_cutoff")]
    frame.frame_id = 6
    frame.capture_started_monotonic_s = .9
    adapter(frame)
    assert len(waits) == 1  # No wait after the capture-relative cutoff.
    assert missing[-1][0] == 6
