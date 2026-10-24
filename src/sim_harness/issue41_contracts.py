"""Offline integration checks with scripted sensor arrays and fake actuation.

These exercise the real stack/provider/controller/cycle. They do not run CARLA,
learned detection, physical stopping, or G1/G2 acceptance.
"""

from dataclasses import asdict

import numpy as np

from autonomy.control_cycle import ControlCycle
from autonomy.interfaces import CameraCalibration, EgoPose, FrameBundle, LaneGraph
from autonomy.obstacle_policy import TrackedGovernancePolicy
from autonomy.operational import operational_stack
from autonomy.route_controller import RouteController
from autonomy.stack import StackConfig
from autonomy.surface_provider import TrackedSurfaceProvider
from navigation_control.types import ControllerConfig, VehicleState, Waypoint
from obstacle_perception.box_depth import DepthPolicy
from obstacle_perception.tracking import TrackDepthFilter
from obstacle_perception.types import PixelBox
from perception.types import Detection
from planning.speed_governor import GovernorConfig, SpeedGovernor


class _Clock:
    value = 100.0

    def __call__(self):
        return self.value


class _Backend:
    generation = 0
    mode = "car"

    def reset(self, *, episode_id):
        self.episode_id = episode_id
        self.generation += 1

    def track(self, rgb):
        if self.mode == "error":
            raise RuntimeError("injected detector failure")
        if self.mode == "empty":
            return ()
        track_id = None if self.mode == "missing_id" else 0
        return (Detection("car", 0.9, PixelBox(0, 0, 40, 40), track_id),)

    def close(self):
        pass


class _Actuator:
    def __init__(self):
        self.packets = []
        self.stops = 0

    def stop(self):
        self.stops += 1

    def apply_packet(self, packet, *, episode_id, sim_time_s, clock):
        if not packet.is_current(episode_id, sim_time_s, monotonic_s=clock()):
            raise ValueError("Expired test packet")
        self.packets.append(packet)


def check_case(fault):
    clock, backend, actuator = _Clock(), _Backend(), _Actuator()
    sim = [0.0]
    depth_policy = DepthPolicy()
    provider = TrackedSurfaceProvider(front_from_rear_m=4.0, depth_policy=depth_policy)
    controller = RouteController(
        ControllerConfig(2.8, 0.5), (Waypoint(0, 0), Waypoint(50, 0)), "a" * 64, dt_s=0.05
    )
    policy = TrackedGovernancePolicy(
        TrackDepthFilter(source_id="fixture", model_version="scripted", depth_policy=depth_policy),
        SpeedGovernor(GovernorConfig(4, 1.5, 1.5, 0.95, 6, 1, 2)),
        provider, controller, dt_s=0.05,
    )
    stack = operational_stack(
        backend, policy, source_id="fixture", model_version="scripted",
        simulation_clock=lambda: sim[0], config=StackConfig(require_depth=True),
    )
    stack.clock = clock
    cycle = ControlCycle(stack, actuator, simulation_clock=lambda: sim[0], clock=clock)
    cycle.reset(episode_id="offline-fixture", graph=LaneGraph((), ()))
    rows, error = [], None
    try:
        for index in range(5):
            clock.value += 0.05
            sim[0] = index * 0.05
            injected = index >= 2
            backend.mode = fault if injected else "car"
            depth = 20.0
            if injected and fault == "near_surface":
                depth = 8.0  # surface 9 m from rear axle; front gap 5 m < stop margin
            if injected and fault == "invalid_depth":
                depth = np.nan
            missing = injected and fault == "missing_depth"
            stale = injected and fault == "stale_capture"
            frame = FrameBundle(
                "offline-fixture", index, sim[0], clock(), EgoPose(VehicleState(0, 0, 0, 0)),
                np.zeros((40, 40, 3), np.uint8),
                CameraCalibration(40, 40, 20, 20, (
                    (0, 0, 1, 1), (-1, 0, 0, 0), (0, -1, 0, 1.5), (0, 0, 0, 1),
                )),
                None if missing else np.full((40, 40), depth),
                None if missing else index, clock() - (0.6 if stale else 0),
            )
            try:
                result = cycle.step(frame)
                rows.append(asdict(result.packet))
            except Exception as exc:
                error = f"{type(exc).__name__}: {exc}"
                break
        startup_braked = bool(rows) and rows[0]["command"]["brake"] == 1
        moved = len(rows) > 1 and rows[1]["command"]["throttle"] > 0
        no_later_throttle = all(row["command"]["throttle"] == 0 for row in rows[2:])
        if error:
            braked = actuator.stops >= 2
        elif fault == "near_surface":
            braked = len(rows) == 5 and all(row["command"]["brake"] > 0 for row in rows[2:])
        else:
            braked = len(rows) == 5 and all(row["command"]["brake"] == 1 for row in rows[2:])
        expected_error = fault in ("missing_depth", "stale_capture")
        passed = startup_braked and moved and no_later_throttle and braked and bool(error) == expected_error
        return {
            "case": fault, "passed": passed, "packets": rows, "error": error,
            "stop_requests_before_cleanup": actuator.stops,
            "route_install_count": controller.mission.route_install_count,
            "physical_stop_verified": False,
            "fixture_configuration": {
                "governor": asdict(policy.governor.config),
                "depth_policy": asdict(depth_policy),
                "tracking": asdict(policy.temporal_filter.policy),
                "gate": asdict(stack.config),
                "controller": asdict(controller._config),
                "route": [[0, 0], [50, 0]], "dt_s": 0.05,
                "front_from_rear_m": 4.0,
            },
        }
    finally:
        cycle.close()


def run_checks():
    cases = [check_case(fault) for fault in (
        "near_surface", "empty", "missing_id", "invalid_depth", "missing_depth",
        "stale_capture", "error",
    )]
    return {
        "status": "OFFLINE_CONTRACT_PASS" if all(c["passed"] for c in cases) else "OFFLINE_CONTRACT_FAIL",
        "scope": "Scripted arrays/detections, stationary ego pose, fake actuator; not physical stopping or CARLA acceptance.",
        "g1_admission": False, "live_acceptance": False, "cases": cases,
    }
