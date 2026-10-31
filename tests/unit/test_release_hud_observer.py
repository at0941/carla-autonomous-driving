"""Diagnostic workload failures stay optional; cached masks are never current."""

from types import SimpleNamespace

import numpy as np
import pytest

from visualisation.release_observer import ReleaseHudObserver


def test_cadence_reuses_only_diagnostic_estimate_and_resets_for_episode():
    calls, records = [], []
    class Lane:
        def predict(self, rgb):
            calls.append(1)
            return np.zeros(rgb.shape[:2], dtype=np.uint8)
    observer = ReleaseHudObserver(Lane(), map_cte=lambda f: 0.,
                                  sink=lambda image, row: records.append(row), period_ticks=2)
    def frame(i, episode="a"):
        return SimpleNamespace(episode_id=episode, frame_id=i, sim_time_s=i*.05,
                               rgb=np.zeros((90,160,3),np.uint8))
    observer(frame(0), None)
    observer(frame(1), None)
    observer(frame(0,"b"), None)
    assert len(calls) == 2
    assert [r["age_ticks"] for r in records] == [0,1,0]
    assert all(not r["control_authority"] for r in records)
    assert all(r["report"]["lane_monitor_status"] == "invalid" for r in records)


def test_model_failure_reaches_optional_boundary_instead_of_becoming_clear():
    class Broken:
        def predict(self, rgb):
            raise RuntimeError("model unavailable")
    observer = ReleaseHudObserver(Broken(), map_cte=lambda f: 0., sink=lambda *a: None)
    with pytest.raises(RuntimeError, match="model unavailable"):
        observer(SimpleNamespace(episode_id="e", frame_id=0, rgb=None), None)
