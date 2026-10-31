"""Slow local model work cannot block the mandatory control interpreter."""

import threading
import time
from types import SimpleNamespace

import numpy as np
import pytest

from autonomy.bounded_local_detector import BoundedLocalDetector
from obstacle_perception.types import CallTiming, DetectionBatch, ObservationMetadata


class Detector:
    generation = 1
    source_id, model_version = "rgb", "model"
    def __init__(self):
        self.backend = SimpleNamespace(episode_id="e")
        self.entered, self.release = threading.Event(), threading.Event()
    def reset(self, **kwargs):
        self.generation += 1
    def track(self, frame):
        self.entered.set()
        assert self.release.wait(2)
        return DetectionBatch(ObservationMetadata("e",frame.frame_id,frame.sim_time_s,"rgb","model"),
                              (),4,4,CallTiming(.01))
    def close(self):
        pass


def frame(i):
    return SimpleNamespace(episode_id="e",frame_id=i,sim_time_s=i*.05,
        rgb=np.zeros((4,4,3),np.uint8),calibration="same",
        capture_started_monotonic_s=time.monotonic())


def test_pending_is_invalid_and_old_result_cannot_satisfy_next_frame():
    backend = Detector()
    detector = BoundedLocalDetector(backend,episode_id="e",budget_s=1.,poll_s=0.)
    try:
        first=frame(1)
        detector.submit(first)
        assert backend.entered.wait(2)
        assert not detector.track(first).valid
        second=frame(2)
        detector.submit(second)
        assert not detector.track(second).valid
        backend.release.set()
        assert detector.worker.work.done.wait(2)
        assert not detector.track(second).valid
        assert backend.generation == 1
    finally:
        backend.release.set()
        detector.close()


def test_completed_current_result_and_payload_guard():
    backend=Detector()
    backend.release.set()
    detector=BoundedLocalDetector(backend,episode_id="e",budget_s=1.,poll_s=0.)
    try:
        current=frame(1)
        detector.submit(current)
        assert detector.worker.work.done.wait(2)
        assert detector.track(current).valid
        altered=frame(1)
        altered.rgb[:]=1
        with pytest.raises(ValueError,match="payload differs"):
            detector.track(altered)
    finally:
        detector.close()
