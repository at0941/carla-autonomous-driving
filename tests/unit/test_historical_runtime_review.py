"""Historical source reproduction cannot bypass current admission or archive hashes."""

import hashlib

import pytest

from autonomy import admission
from scripts.operational_evidence import verify_historical_runtime


def test_retained_bytes_are_verified_before_current_admission(tmp_path, monkeypatch):
    f = tmp_path / "src/runtime.py"
    f.parent.mkdir()
    f.write_bytes(b"reviewed current")
    old = b"measured source"
    expected = hashlib.sha256(old).hexdigest()
    monkeypatch.setattr(admission, "load_admitted_baseline", lambda path: pytest.fail("must check archive first"))
    with pytest.raises(ValueError, match="Historical measured runtime"):
        verify_historical_runtime(tmp_path, "src/runtime.py", expected, old+b"tamper")


def test_unreviewed_current_drift_is_still_rejected(tmp_path, monkeypatch):
    f = tmp_path / "src/runtime.py"
    f.parent.mkdir()
    f.write_bytes(b"unreviewed")
    old = b"measured source"
    def reject(path):
        raise ValueError("Admitted source inventory mismatch")
    monkeypatch.setattr(admission, "load_admitted_baseline", reject)
    with pytest.raises(ValueError, match="source inventory"):
        verify_historical_runtime(tmp_path, "src/runtime.py", hashlib.sha256(old).hexdigest(), old)


def test_reviewed_current_drift_requires_complete_admission(tmp_path, monkeypatch):
    f = tmp_path / "src/runtime.py"
    f.parent.mkdir()
    f.write_bytes(b"reviewed current")
    checked = []
    monkeypatch.setattr(admission, "load_admitted_baseline", lambda path: checked.append(path))
    old = b"measured source"
    verify_historical_runtime(tmp_path, "src/runtime.py", hashlib.sha256(old).hexdigest(), old)
    assert checked == [tmp_path / "configs/mission_baseline.json"]
