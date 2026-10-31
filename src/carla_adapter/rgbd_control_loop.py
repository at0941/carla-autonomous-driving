"""Owned exact-frame RGB/depth capture connected to the shared control cycle.

This is a composable loop, not a scenario acceptance runner. Production startup
uses create_baseline_rgbd_loop, which retains the existing admission checks.
"""

import json
import math
import threading
import time
from dataclasses import asdict
from pathlib import Path

import numpy as np

from autonomy.baseline_operation import baseline_operational_stack
from autonomy.control_cycle import ControlCycle
from autonomy.interfaces import EgoPose
from autonomy.watchdog import WatchdogPacketActuator
from geometry.camera import CameraIntrinsics

from .control_cycle import AcknowledgedPacketActuator


class CycleJournal:
    """Exclusive-create JSONL record; flush each event and never overwrite a run.

    Flush does not guarantee durability through power loss. Capture arrays and
    video are separate evidence owned by the scenario runner.
    """

    def __init__(self, path, *, provenance):
        self._lock = threading.RLock()
        self._file = Path(path).open("x", encoding="utf-8", newline="\n")
        try:
            self.write({"event": "run_started", "provenance": provenance})
        except Exception:
            self._file.close()
            raise

    def write(self, event):
        line = json.dumps(event, allow_nan=False, sort_keys=True)
        with self._lock:
            self._file.write(line + "\n")
            self._file.flush()

    def close(self):
        with self._lock:
            self._file.close()


class RGBDControlLoop:
    """One tick, exact capture join, stack and acknowledged packet dispatch.

    Inputs are already opened and reset by their lifecycle owners. A failure
    closes the control cycle and makes this loop terminal. Construct a new loop
    and explicitly reset the stack for another episode. The owner must close
    sensors/world independently. The baseline factory attaches a watchdog;
    directly constructed test loops may omit it.
    """

    def __init__(self, owner, capture, cycle, *, calibration, ego_pose,
                 established_depth_convention, capture_timeout_s, journal,
                 clock=time.monotonic, watchdog=None, warmup_backend=None, frame_inputs=()):
        if (isinstance(capture_timeout_s, bool)
                or not isinstance(capture_timeout_s, (int, float))
                or not math.isfinite(capture_timeout_s) or capture_timeout_s <= 0):
            raise ValueError("Positive finite capture timeout required")
        if established_depth_convention not in ("axial", "radial"):
            raise ValueError("Depth convention must be independently established")
        self.owner, self.capture, self.cycle = owner, capture, cycle
        self.calibration, self.ego_pose = calibration, ego_pose
        self.depth_convention = established_depth_convention
        self.capture_timeout_s, self.journal, self.clock = capture_timeout_s, journal, clock
        self.frame_inputs = tuple(frame_inputs)
        self.watchdog = watchdog
        self._closed = False
        self._capture_frame = None
        self._warmup_backend = warmup_backend
        self._warmed_generation = None
        self._warmup_source = None
        self._operational_started = False
        self.capture_stages = {}

    @property
    def warmup_ready(self):
        if self._warmup_backend is None:
            return True
        if self._warmed_generation != self._warmup_backend.generation:
            self._warmed_generation = None
            self._warmup_source = None
        return not self._closed and self._warmed_generation is not None

    def warm_up_backend(self, *, calls, hold_brake, archive_source=None):
        """Warm the reset backend while braked; never evaluate policy or emit packets.

        The synchronous owner does not tick during inference. The operational
        watchdog is not armed until step(); no positive command has been sent.
        Capture/backend/logging errors close the loop and request braking.
        """
        try:
            if (self._closed or self._warmup_backend is None or self._operational_started
                    or type(calls) is not int or calls < 1):
                raise RuntimeError("Warm-up requires a fresh pre-operational loop")
            if self.watchdog is not None:
                status = self.watchdog.status()
                if status["fault"] is not None or status["deadline_monotonic_s"] is not None:
                    raise RuntimeError("Warm-up requires an unarmed, fault-free watchdog")
            backend = self._warmup_backend
            generation = backend.generation
            self._warmed_generation = None
            self.journal.write({"event": "warmup_started", "generation": generation})
            for _ in range(calls):
                self._capture_frame = None
                try:
                    before = hold_brake()
                    frame = self._capture(warmup=True)
                    started = self.clock()
                    backend.track(frame.rgb)  # Discard; never enters FrameDetector/filter/policy.
                    elapsed = self.clock() - started
                    after = hold_brake()
                    if backend.generation != generation:
                        raise RuntimeError("Detector reset during warm-up")
                    self._warmup_source = (frame.frame_id, frame.sim_time_s)
                    self.journal.write({
                        "event": "warmup_result_discarded", "frame_id": frame.frame_id,
                        "sim_time_s": frame.sim_time_s, "tracking_wall_s": elapsed,
                        "generation": generation, "brake_before": before, "brake_after": after,
                        "motion_authorized": False,
                    })
                finally:
                    if archive_source is not None and self._capture_frame is not None:
                        archive_source()
            self.journal.write({"event": "warmup_complete", "generation": generation,
                                "motion_authorized": False})
            self._warmed_generation = generation
        except Exception:
            self._warmed_generation = None
            self._closed = True
            self.cycle.close()
            raise

    def _capture(self, *, warmup=False):
        if self.capture.callback_errors:
            raise RuntimeError("Sensor callback failure: " + "; ".join(self.capture.callback_errors))
        started = self.clock()  # Before the tick, never receipt/inference completion.
        if self.watchdog is not None and not warmup:
            self.watchdog.check()
        self.capture_stages = {}
        frame_id = self.owner.tick()
        ticked = self.clock()
        ego = self.ego_pose()
        posed = self.clock()
        self._capture_frame = frame_id
        aligned = self.capture.capture(
            frame_id, ego, timeout_s=self.capture_timeout_s
        )
        joined = self.clock()
        if self.capture.callback_errors:
            raise RuntimeError("Sensor callback failed during capture")
        if aligned.frame_id != frame_id:
            raise ValueError("Joined capture differs from owned tick")
        bundle = aligned.to_bundle(
            self.calibration, established_depth_convention=self.depth_convention,
            capture_started_monotonic_s=started,
        )
        if not warmup and self._warmup_source is not None and (
            bundle.frame_id <= self._warmup_source[0]
            or bundle.sim_time_s <= self._warmup_source[1]
        ):
            raise ValueError("Operational capture must follow discarded warm-up sources")
        bundled = self.clock()
        self.capture_stages.update(tick_s=ticked-started, ego_s=posed-ticked,
                                   join_s=joined-posed, bundle_s=bundled-joined)
        self.journal.write({
            "phase": "warmup" if warmup else "operational",
            "event": "capture_joined", "episode_id": bundle.episode_id,
            "frame_id": bundle.frame_id, "sim_time_s": bundle.sim_time_s,
            "capture_started_monotonic_s": started,
            "received_monotonic_s": bundle.received_monotonic_s,
        })
        if not warmup:
            for index, frame_input in enumerate(self.frame_inputs):
                before = self.clock()
                frame_input(bundle)
                self.capture_stages[f"input_{index}_s"] = self.clock()-before
        return bundle

    def step(self):
        if self._closed:
            raise RuntimeError("RGB/depth control loop is closed")
        self._capture_frame = None
        try:
            if not self.warmup_ready:
                raise RuntimeError("Warm-up required after the last detector reset")
            self._operational_started = True
            if self.watchdog is not None:
                self.watchdog.begin_cycle()
            self.journal.write({"event": "cycle_started", "monotonic_s": self.clock()})
            result = self.cycle.capture_and_step(self._capture)
            self.journal.write({
                "event": "command_acknowledged", **asdict(result),
                "capture_stages": self.capture_stages,
                "watchdog": self.watchdog.status() if self.watchdog is not None else None,
            })
            return result
        except Exception as error:
            # This also stops after a post-dispatch logging failure. Do not allow
            # the next tick to use an unrecorded command or a failed sensor.
            self._closed = True
            try:
                self.cycle.close()
            except Exception as stop_error:
                raise stop_error from error
            try:
                self.journal.write({
                    "event": "cycle_failed", "frame_id": self._capture_frame,
                    "error_type": type(error).__name__, "reason": str(error),
                    "capture_stages": self.capture_stages,
                    "stop_requested": True, "physical_stop_verified": False,
                    "watchdog": self.watchdog.status() if self.watchdog is not None else None,
                })
            except Exception as log_error:
                if hasattr(error, "add_note"):
                    error.add_note(f"Fault journal also failed: {log_error}")
            raise

    def close(self):
        try:
            try:
                if not self._closed:
                    self._closed = True
                    self.cycle.close()
            finally:
                if self.watchdog is not None:
                    self.watchdog.close()
        finally:
            self.journal.close()


def create_baseline_rgbd_loop(
    owner, capture, adapter, backend, policy, *, baseline_path, source_id,
    model_version, established_depth_convention, capture_timeout_s,
    episode_id, graph, journal, pre_operational_warmup=False, observers=(), frame_inputs=(),
):
    """Build from the existing gated baseline; no operational-status override.

    The active owner, vehicle, capture rig, backend and policy are supplied by
    the scenario owner. This function does not spawn actors or select routes.
    """
    try:
        owner._require_owner()
        if capture.owner is not owner or capture.vehicle is not adapter.vehicle:
            raise ValueError("Capture and actuator must share the owned world and ego")
        if capture.joiner.episode_id != episode_id:
            raise ValueError("Capture episode differs from control episode")

        def current_sim_time():
            return owner.world.get_snapshot().timestamp.elapsed_seconds

        # This call rejects a candidate/unfrozen baseline before any loop tick.
        stack = baseline_operational_stack(
            backend, policy, baseline_path=baseline_path, source_id=source_id,
            model_version=model_version, simulation_clock=current_sim_time,
        )
        try:
            baseline = json.loads(Path(baseline_path).read_text())
            freeze = baseline["baseline_threshold_freeze"]
            if asdict(capture.rig) != freeze["camera_rig"]:
                raise ValueError("Installed capture rig differs from admitted rig")
            if owner.timing.fixed_delta_seconds != freeze["fixed_delta_seconds"]:
                raise ValueError("World timestep differs from admitted timestep")
            rig = capture.rig
            intrinsics = CameraIntrinsics.from_horizontal_fov(
                rig.width, rig.height, math.radians(rig.fov_deg)
            )
            matrix = np.array([
                [0, 0, 1, rig.x_actor_m + adapter.geometry.rear_axle_offset_m],
                [-1, 0, 0, 0], [0, -1, 0, rig.z_actor_m], [0, 0, 0, 1],
            ], dtype=float)
            cycle = ControlCycle(
                stack, AcknowledgedPacketActuator(adapter, owner.client),
                simulation_clock=current_sim_time, observers=observers,
            )
            loop = RGBDControlLoop(
                owner, capture, cycle, calibration=intrinsics.calibration(matrix),
                ego_pose=lambda: EgoPose(adapter.state(), adapter.vehicle.get_transform().location.z),
                established_depth_convention=established_depth_convention,
                capture_timeout_s=capture_timeout_s, journal=journal,
                warmup_backend=backend if pre_operational_warmup else None,
                frame_inputs=frame_inputs,
            )
            cycle.reset(episode_id=episode_id, graph=graph)
            # Reset requests an initial stop before the watchdog wrapper exists.
            # The budget remains the admitted maximum processing wall duration;
            # no mission status, TTL or threshold is widened by this wrapper.
            watchdog = WatchdogPacketActuator(
                cycle.actuator, timeout_s=freeze["operational_gate"]["max_step_wall_s"]
            )
            cycle.actuator = watchdog
            loop.watchdog = watchdog
            return loop
        except Exception:
            stack.close()
            raise
    except Exception:
        adapter.stop()
        raise


class LidarFrameInput:
    """Join the same owned frame before policy; source loss stays UNKNOWN.

    The caller resets the LiDAR source with the episode before starting. This
    adapter does not authorize clearance or add ticks. Its read cost is part of
    the original capture age and watchdog budget.
    """

    def __init__(self, capture, source, journal, *, timeout_s, pose_provider,
                 join_budget_s=None, clock=time.monotonic):
        if not math.isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError("Positive finite LiDAR timeout required")
        self.capture, self.source, self.journal = capture, source, journal
        self.timeout_s, self.pose_provider = timeout_s, pose_provider
        if join_budget_s is not None and (not math.isfinite(join_budget_s) or join_budget_s <= 0
                                          or not callable(getattr(source, "mark_missing", None))):
            raise ValueError("Bounded join requires a positive budget and exact-frame invalidation")
        self.join_budget_s, self.clock = join_budget_s, clock

    def __call__(self, frame):
        try:
            timeout = self.timeout_s
            if self.join_budget_s is not None:
                timeout = min(timeout, frame.capture_started_monotonic_s + self.join_budget_s - self.clock())
                if timeout <= 0:
                    raise TimeoutError("LiDAR capture join budget exhausted")
            sweep = self.capture.read(frame.frame_id, timeout_s=timeout)
            if self.capture.callback_errors:
                raise RuntimeError("LiDAR sensor callback failed")
            pose, progress = self.pose_provider(frame)
            self.source.observe(sweep, ego_pose=pose, ego_s_m=progress)
        except Exception as error:
            if self.join_budget_s is None:
                self.source.reset(episode_id=frame.episode_id)
            else:
                self.source.mark_missing(frame, "capture_missing_before_join_cutoff")
            self.journal.write(dict(event="lidar_input_invalid", frame_id=frame.frame_id,
                                    error=f"{type(error).__name__}: {error}"))
