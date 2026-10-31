"""Composed sensor-to-actuator demonstration must move, brake and stay held."""

import json

from sim_harness.release_demo import run_demo


def test_sensor_fusion_route_actuator_and_guidance_share_an_episode(tmp_path):
    output = tmp_path / "demo"
    result = run_demo(output)
    assert result["passed"]
    assert result["positive_commands"] > 0
    rows = [json.loads(line) for line in (output / "cycles.jsonl").read_text().splitlines()]
    assert len({r["episode_id"] for r in rows}) == 1
    assert all(r["lidar_error"] is None for r in rows)
    assert all(r["command"]["brake"] == 1 for r in rows[20:])
    assert any(r["guidance"]["eta_state"] == "moving" for r in rows)
    assert rows[-1]["guidance"]["eta_state"] == "paused"
    assert result["route_install_count"] == 1


def test_missing_current_lidar_brakes_in_composed_runtime(tmp_path):
    output = tmp_path / "dropout"
    result = run_demo(output, missing_lidar_frames=(5,))
    assert result["passed"]
    rows = [json.loads(line) for line in (output / "cycles.jsonl").read_text().splitlines()]
    assert rows[4]["command"]["throttle"] > 0
    assert rows[5]["command"]["throttle"] == 0 and rows[5]["command"]["brake"] == 1
    assert not rows[5]["diagnostics"]["observation_valid"]
