"""UR10 through the script API (figaroh-plus#301, #217)."""

import pytest

pytest.importorskip("figaroh.calibration.script")

from examples.ur10 import script_api  # noqa: E402


def test_both_tasks_run_from_arrays(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    calibration, identification = script_api.run()
    assert calibration.valid and identification.valid
    assert calibration.run.data == {} == identification.run.data
    assert list(tmp_path.iterdir()) == []
    quality = {m.name: m.value for m in calibration.quality + identification.quality}
    assert quality["validation.effort_rmse"] < 0.5
