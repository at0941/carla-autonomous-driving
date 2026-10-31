"""Single-owner composition of sensor fusion, control and diagnostic observers.

Callers supply admitted components for live use. This class grants no admission,
starts no simulator, and cannot turn an empty observation into clearance.
"""

import json
from dataclasses import asdict

from autonomy.control_cycle import ControlCycle
from planning.wayfinder import RouteTracker


class ReleaseApplication:
    """Feed aligned RGB-D and LiDAR through the same policy and dispatch boundary.

    LiDAR faults invalidate its source so required-source fusion requests HOLD.
    A failed mandatory journal write stops and latches the control cycle. Optional
    observers run inside its deadline boundary and cannot authorize control.
    """

    def __init__(self, stack, actuator, lidar, guidance, *, simulation_clock,
                 clock, journal, observers=()):
        self.lidar = lidar
        self.guidance = guidance
        self.journal = journal
        self.cycle = ControlCycle(stack, actuator, simulation_clock=simulation_clock,
                                  clock=clock, observers=observers)
        self.episode_id = None

    def reset(self, *, episode_id, graph):
        self.cycle.actuator.stop()
        self.guidance = RouteTracker(self.guidance.route, self.guidance.policy,
                                     self.guidance.search_window_m)
        self.lidar.reset(episode_id=episode_id)
        self.cycle.reset(episode_id=episode_id, graph=graph)
        self.episode_id = episode_id

    def step(self, frame, sweep=None, *, ego_pose=None, ego_s_m=0.0):
        try:
            # Never reuse an earlier sweep after a missing/failed current input.
            if sweep is None:
                self.lidar.reset(episode_id=self.episode_id)
            lidar_error = None
            if sweep is not None:
                try:
                    self.lidar.observe(sweep, ego_pose=ego_pose, ego_s_m=ego_s_m)
                except Exception as error:
                    self.lidar.reset(episode_id=self.episode_id)
                    lidar_error = f"{type(error).__name__}: {error}"
            result = self.cycle.step(frame)
            state = frame.ego.state
            guidance = self.guidance.update(frame.sim_time_s, state.x_m, state.y_m,
                                            state.speed_mps)
            row = dict(episode_id=frame.episode_id, frame_id=frame.frame_id,
                       sim_time_s=frame.sim_time_s, command=asdict(result.packet.command),
                       diagnostics=asdict(result.packet.diagnostics),
                       guidance=guidance.to_dict(), lidar_error=lidar_error,
                       observer_errors=list(self.cycle.observer_errors),
                       dispatch_monotonic_s=result.dispatch_monotonic_s,
                       acknowledged_monotonic_s=result.acknowledged_monotonic_s)
            self.journal.write(json.dumps(row) + "\n")
            self.journal.flush()
            return result
        except Exception as error:
            self.cycle._stop(error)
            raise

    def close(self):
        self.cycle.close()
