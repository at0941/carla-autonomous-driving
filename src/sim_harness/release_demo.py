"""End-to-end synthetic release demonstration, not physical acceptance evidence."""

import hashlib
import json
from dataclasses import replace

from autonomy.interfaces import LaneGraph
from autonomy.lidar_fusion import FusedObservationProvider, LidarCorridorSource
from autonomy.obstacle_policy import TrackedGovernancePolicy
from autonomy.operational import operational_stack
from autonomy.release import ReleaseApplication
from autonomy.route_controller import RouteController
from autonomy.surface_provider import TrackedSurfaceProvider
from navigation_control.types import ControllerConfig, Waypoint
from obstacle_perception.box_depth import DepthPolicy
from obstacle_perception.lidar_synthetic import Scene, SceneBox, synthetic_sweep
from obstacle_perception.tracking import TrackDepthFilter
from obstacle_perception.types import DetectionObservation, PixelBox
from perception.types import Detection
from planning.corridor import RouteGeometry
from planning.speed_governor import GovernorConfig, SpeedGovernor
from planning.wayfinder import Maneuver, RouteTracker, SpeedPolicy, WayfinderRoute
from sim_harness.kinematic import KinematicWorld
from sim_harness.synthetic import SyntheticDetection, SyntheticFrame, SyntheticScenario


class SyntheticClock:
    """Controlled host time; synthetic timings are never laptop latency claims."""
    value = 100.0

    def __call__(self):
        return self.value


def run_demo(output, *, observers=(), missing_lidar_frames=()):
    output.mkdir(parents=True, exist_ok=False)
    clock = SyntheticClock()
    box = PixelBox(60, 20, 100, 70)
    frames = tuple(SyntheticFrame(i, (SyntheticDetection(
        DetectionObservation("car", .9, box, 1), 30. if i < 20 else 6.),))
        for i in range(40))
    scenario = SyntheticScenario(frames)
    world = KinematicWorld(scenario=scenario, clock=clock)
    current, graph = world.reset(seed=42)
    shared = [current]

    class Backend:
        generation = 0
        def reset(self, *, episode_id):
            self.episode_id = episode_id
            self.generation += 1
        def track(self, rgb):
            script = scenario.at(shared[0].frame_id)
            return tuple(Detection(d.detection.class_name, d.detection.confidence,
                                   d.detection.box, d.detection.track_id)
                         for d in script.observations)
        def close(self):
            pass

    class Actuator:
        stops = 0
        def stop(self):
            self.stops += 1
        def apply_packet(self, packet, *, episode_id, sim_time_s, clock):
            if not packet.is_current(episode_id, sim_time_s, monotonic_s=clock()):
                raise ValueError("expired synthetic command")
            shared[0] = world.step(packet)

    route_hash = hashlib.sha256(b"explicit-synthetic-straight-60m").hexdigest()
    route = WayfinderRoute("synthetic", route_hash, route_hash, "start", "goal",
                          "a", "b", ("a", "b"), ("ab",), (0, 2),
                          ((0., 0., 0.), (60., 0., 0.)),
                          (Maneuver("arrive", 60., "ab", "ab", None, 0.),))
    controller = RouteController(ControllerConfig(2.8, .5),
                                 (Waypoint(0, 0), Waypoint(60, 0)), route_hash, dt_s=.05)
    lidar = LidarCorridorSource(RouteGeometry(((0, 0), (60, 0))))
    depth_policy = DepthPolicy()
    provider = FusedObservationProvider(TrackedSurfaceProvider(
        front_from_rear_m=3.8, depth_policy=depth_policy), lidar)
    policy = TrackedGovernancePolicy(
        TrackDepthFilter(source_id=scenario.source_id, model_version=scenario.model_version,
                         depth_policy=depth_policy),
        SpeedGovernor(GovernorConfig(4., 1.497566177392398, 1.5, .95, 6., 1., 2.)),
        provider, controller, dt_s=.05)
    stack = operational_stack(Backend(), policy, source_id=scenario.source_id,
                              model_version=scenario.model_version,
                              simulation_clock=lambda: shared[0].sim_time_s)
    stack.clock = clock
    actuator = Actuator()
    rows = []
    with (output / "cycles.jsonl").open("x") as journal:
        app = ReleaseApplication(stack, actuator, lidar, RouteTracker(route, SpeedPolicy()),
                                 simulation_clock=lambda: shared[0].sim_time_s,
                                 clock=clock, journal=journal, observers=observers)
        app.reset(episode_id=current.episode_id, graph=LaneGraph((), ()))
        try:
            for i in range(80):
                clock.value += .05
                frame = replace(shared[0], received_monotonic_s=clock(),
                                capture_started_monotonic_s=clock())
                # Scripted perception distances are not inferred from actor truth.
                scene = Scene(boxes=(SceneBox(32. if i < 20 else 8., 0., 4., 2., 1.5),)
                              if i < 40 else ())
                sweep = synthetic_sweep(scene, episode_id=frame.episode_id,
                                        frame_id=i, sim_time_s=frame.sim_time_s)
                result = app.step(frame, None if i in missing_lidar_frames else sweep)
                rows.append(dict(frame=i, throttle=result.packet.command.throttle,
                                 brake=result.packet.command.brake,
                                 target_mps=policy.last_target_mps))
        finally:
            app.close()
            world.close()
    passed = (any(r["throttle"] > 0 for r in rows[:20])
              and all(r["throttle"] == 0 and r["brake"] == 1 for r in rows[20:])
              and controller.mission.route_install_count == 1)
    summary = dict(passed=passed, origin="synthetic sensor and detector fixture",
                   steps=len(rows), route_install_count=controller.mission.route_install_count,
                   positive_commands=sum(r["throttle"] > 0 for r in rows),
                   stop_and_hold_frames=60, autonomous_resume=False,
                   host_latency="NOT_MEASURED: controlled synthetic clock",
                   live_acceptance="NOT_RUN", model_accuracy="NOT_MEASURED",
                   components=["RGB-D", "FrameDetector", "TrackDepthFilter", "LiDAR",
                               "required-source fusion", "route controller", "governor",
                               "kinematic actuator", "wayfinder", "JSONL"], rows=rows)
    (output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    return summary
