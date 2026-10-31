"""Parked execution may never pass a positive policy command to dispatch."""
# ruff: noqa: TID251 -- adapter boundary test

import json
from types import SimpleNamespace

from autonomy.interfaces import ControlPacket, Diagnostics
from carla_adapter.release_runner import ParkedStack, main
from navigation_control.types import ControlCommand


def test_parked_wrapper_preserves_source_and_deadline_but_forces_brake():
    packet = ControlPacket("e", 7, 1., 1.1, ControlCommand(.1, .8, 0.), Diagnostics(), 100.)
    stack = ParkedStack(SimpleNamespace(step=lambda frame: packet))
    result = stack.step(None)
    assert result.command == ControlCommand(0, 0, 1)
    assert result.source_frame_id == 7 and result.valid_until_monotonic_s == 100.
    assert stack.proposed_command.throttle == .8
    assert packet.command.throttle == .8


def test_default_preflight_does_not_execute_or_connect(tmp_path, monkeypatch):
    import carla_adapter.release_runner as runner
    monkeypatch.setattr(runner, "execute", lambda *a: (_ for _ in ()).throw(AssertionError("live called")))
    target = tmp_path / "preflight"
    assert main(["--output", str(target)]) == 0
    row = json.loads((target / "summary.json").read_text())
    assert row["status"] == "OFFLINE_PREFLIGHT_PASS"
    assert row["motion_authorized"] is False


def test_parked_capture_checks_drift_before_control_and_records_actual_speed():
    import pytest

    from autonomy.interfaces import EgoPose
    from carla_adapter.release_runner import require_parked_pose
    from navigation_control.types import VehicleState
    report = {}
    pose = EgoPose(VehicleState(0,0,0,.01))
    assert require_parked_pose(pose, report) is pose
    assert report["max_observed_speed_mps"] == .01
    with pytest.raises(RuntimeError, match="vehicle motion"):
        require_parked_pose(EgoPose(VehicleState(0,0,0,.2)), report)
