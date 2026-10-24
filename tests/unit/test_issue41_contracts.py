"""The offline runner must exercise positive dispatch before each injected fault."""

from sim_harness.issue41_contracts import run_checks


def test_scripted_integration_contracts():
    report = run_checks()
    assert report["status"] == "OFFLINE_CONTRACT_PASS", report
    assert not report["g1_admission"] and not report["live_acceptance"]
    assert len(report["cases"]) == 7
    for case in report["cases"]:
        assert case["passed"]
        assert case["route_install_count"] == 1
        assert not case["physical_stop_verified"]
        assert case["packets"][1]["command"]["throttle"] > 0
        assert all(row["command"]["throttle"] == 0 for row in case["packets"][2:])
