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
