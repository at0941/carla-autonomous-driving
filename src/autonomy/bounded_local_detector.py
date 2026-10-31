"""Bounded local inference using the existing exact-frame detector worker."""

import time

import numpy as np

from obstacle_perception.types import CallTiming, DetectionBatch, ObservationMetadata
from perception.async_detector import AsyncDetector


class _TrackingBackend:
    def __init__(self, detector):
        self.detector = detector
        self.initial_reset = True

    def reset(self, *, episode_id):
        # Ownership transfer after startup warm-up, not an episode reset.
        warmed = self.initial_reset and self.detector.backend.episode_id == episode_id
        self.initial_reset = False
        if not warmed:
            self.detector.reset(episode_id=episode_id)

    def detect(self, frame):
        return self.detector.track(frame)

    def close(self):
        self.detector.close()


class BoundedLocalDetector:
    """Preserve the admitted local model; late/currently absent data is UNKNOWN.

    Capture owner submits before other sensor work. Stack copies are checked
    against the submitted immutable RGB/calibration. Only the identical source
    work is polled; no earlier frame or valid-empty result is substituted.
    """

    def __init__(self, detector, *, episode_id, budget_s, poll_s, clock=time.monotonic, dispatch_reserve_s=.02):
        self.detector, self.budget_s, self.poll_s, self.clock = detector, budget_s, poll_s, clock
        self.dispatch_reserve_s = dispatch_reserve_s
        self.worker = AsyncDetector(_TrackingBackend(detector), clock=clock)
        self.worker.reset(episode_id=episode_id)
        self.episode_id = episode_id
        self.frame = None
        self.last_valid = False
        self.last_completed = None

    @property
    def generation(self):
        return self.detector.generation

    def reset(self, *, episode_id):
        self.worker.reset(episode_id=episode_id)
        self.episode_id, self.frame = episode_id, None

    def submit(self, frame):
        previous = self.worker.work
        if previous is not None and previous.done.is_set():
            self.last_completed = previous
        self.last_valid = False
        self.frame = frame
        return self.worker.submit(frame, deadline=frame.capture_started_monotonic_s + self.budget_s)

    def warm_up(self, frame):
        # Braked startup only; this result is never passed to policy.
        if not self.worker.submit(frame, deadline=self.clock() + 30.):
            raise RuntimeError("Unable to submit discarded local warm-up")
        if not self.worker.work.done.wait(30.):
            raise TimeoutError("Local worker warm-up timed out")
        if self.worker.work.error:
            raise RuntimeError(self.worker.work.error)

    def track(self, frame):
        submitted = self.frame
        if submitted is None or (submitted.episode_id, submitted.frame_id, submitted.sim_time_s) != (
            frame.episode_id, frame.frame_id, frame.sim_time_s
        ):
            raise ValueError("Local inference source was not submitted")
        if submitted.calibration != frame.calibration or not np.array_equal(submitted.rgb, frame.rgb):
            raise ValueError("Local inference source payload differs")
        work = self.worker.work
        remaining = frame.capture_started_monotonic_s + self.budget_s - self.dispatch_reserve_s - self.clock()
        if work is not None and work.frame is submitted and not work.done.is_set():
            # Shared capture-relative join cutoff leaves dispatch reserve inside
            # the unchanged outer watchdog/TTL; no wait can extend that cutoff.
            work.done.wait(min(self.poll_s, max(0., remaining)))
        batch = self.worker.poll(submitted)
        self.last_valid = batch is not None
        if batch is not None:
            return batch
        return DetectionBatch(ObservationMetadata(frame.episode_id, frame.frame_id,
            frame.sim_time_s, self.detector.source_id, self.detector.model_version), (),
            frame.rgb.shape[1], frame.rgb.shape[0], CallTiming(0), False,
            "local_inference_pending_failed_or_expired")

    detect = track

    def close(self):
        self.worker.close()
        # Startup/local backend is finite; drain before the outer owner closes
        # the same model. Braking is requested before stack.close by ControlCycle.
        self.worker._thread.join()
