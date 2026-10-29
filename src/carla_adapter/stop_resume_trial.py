"""Issue40 per-trial recorder/removal lifecycle; no actor truth enters policy.

Call after the SAME shared sensor -> stack -> packet -> actuator cycle. This
observer cannot generate commands or authorize execution. The owner still must
pass production admission before connecting. ScenarioObstacle owns destroy and
its failure-preserving presence contract. The observer never skips failed rows.
"""

import json
from dataclasses import asdict
from pathlib import Path

from evaluation.scenarios import RemovalSchedule


class StopResumeTrial:
    def __init__(self, definition, obstacle, output, *, dt_s):
        self.definition, self.obstacle = definition, obstacle
        self.schedule = RemovalSchedule(definition.removal, dt_s)
        self.directory = Path(output)
        self.directory.mkdir(parents=True, exist_ok=False)
        self.rows = []
        self.failed = False
        self.moved = False

    def record(self, frame, packet, policy, *, acknowledged, evaluation):
        """Evaluation is copied ONLY to the separate truth stream, never policy.

        Caller must check packet expiry at actual dispatch; acknowledged means a
        successful dispatch response, not merely a queued request. Failure is
        conservative and disarms removal. No retry fabricates removal success.
        """
        self.moved |= frame.ego.state.speed_mps > 0.1
        observation = policy.last_observation
        matching = observation is not None and (
            observation.metadata.episode_id, observation.metadata.frame_id,
            observation.metadata.sim_time_s) == (frame.episode_id, frame.frame_id, frame.sim_time_s)
        blocking = matching and observation.obstacle_gap_m is not None
        packet_matches = (packet.episode_id, packet.source_frame_id, packet.source_sim_time_s) == (
            frame.episode_id, frame.frame_id, frame.sim_time_s)
        qualifying = (packet_matches and self.moved and policy.obstacle_hold and policy.behaviour == "HOLD"
                      and blocking and policy.observation_valid and acknowledged
                      and not (not packet.diagnostics.observation_valid) and not policy.last_emergency
                      and packet.command.throttle == 0 and packet.command.brake == 1)
        requested = self.schedule.update(
            frame.sim_time_s, frame.ego.state.speed_mps,
            obstacle_hold=qualifying, obstacle_in_path=blocking,
            observation_valid=policy.observation_valid and matching,
            fault=not acknowledged or (not packet.diagnostics.observation_valid))
        removal = None
        if requested:
            try:
                removal = self.obstacle.remove(frame=frame.frame_id, sim_time_s=frame.sim_time_s,
                                               reason="qualified_sensor_obstacle_hold")
            except Exception as error:
                self.failed = True
                removal = dict(destroyed=False, error=f"{type(error).__name__}: {error}")
        coverage = getattr(policy.observation_provider, "last_coverage", None)
        row = dict(episode_id=frame.episode_id, frame_id=frame.frame_id,
                   sim_time_s=frame.sim_time_s, speed_mps=frame.ego.state.speed_mps,
                   behaviour=policy.behaviour, target_mps=policy.last_target_mps,
                   valid=policy.observation_valid, acknowledged=acknowledged,
                   blocking=bool(blocking), qualifying_hold=bool(qualifying),
                   clear_count=policy.guard.last_clear_count,
                   clear_duration_s=policy.guard.last_clear_duration_s,
                   coverage=None if coverage is None else asdict(coverage),
                   removal_requested=requested, removal_result=removal,
                   obstacle_present=self.obstacle.present,
                   emergency=(not packet.diagnostics.observation_valid) or policy.last_emergency)
        self.rows.append(row)
        with (self.directory / "policy.jsonl").open("a") as stream:
            stream.write(json.dumps(row, allow_nan=False) + "\n")
        with (self.directory / "evaluation.jsonl").open("a") as stream:
            stream.write(json.dumps(dict(frame_id=frame.frame_id, sim_time_s=frame.sim_time_s,
                                         truth=evaluation), allow_nan=False) + "\n")
        return row
