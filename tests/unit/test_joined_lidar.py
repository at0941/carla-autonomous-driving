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
