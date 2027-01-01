"""TIAGo calibration reference workflow (C4, #29).

``reference_run.py`` fits, reports every frozen held-out session, exports the
URDF and PAL files, reloads them, and archives the run. The run directory
must hold every artifact, the reloaded models must predict the fit, and the
held-out numbers must be the protocol's.
"""

import json
import os
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
TIAGO = ROOT / "examples" / "tiago"

ARTIFACTS = [
    "report.html",
    "verdict.json",
    "provenance.json",
    "reproduction.json",
    "calibrated.urdf",
    "master_calibration.yaml",
    "master_calibration_conservative.yaml",
    "heldout.json",
    "corrections.json",
    "export_check.json",
]


@pytest.fixture(scope="module")
def run_dir(tmp_path_factory):
    root = tmp_path_factory.mktemp("runs")
    env = dict(os.environ, MPLBACKEND="Agg")
    proc = subprocess.run(
        [sys.executable, "reference_run.py", "--root", str(root)],
        cwd=TIAGO,
        env=env,
        capture_output=True,
        text=True,
        timeout=600,
    )
    dirs = list(root.glob("*/calibration/*"))
    assert len(dirs) == 1, proc.stdout[-2000:] + proc.stderr[-2000:]
    return dirs[0], proc


def test_writes_every_artifact(run_dir):
    path, _ = run_dir
    for name in ARTIFACTS:
        assert (path / name).is_file(), name


def test_succeeds_or_only_lacks_committed_revisions(run_dir):
    """Nothing is missing but, from a dirty checkout, the revisions.

    ``revisions`` is ``ok`` only on a clean checkout (as in
    test_run_record.py); a run from uncommitted code fails on it alone.
    """
    path, proc = run_dir
    sys.path.insert(0, str(ROOT))
    from examples.run_record import audit, missing

    gaps = missing(audit(path))
    assert set(gaps) <= {"revisions"}, gaps
    if gaps:
        assert proc.returncode == 1
        assert "archive incomplete: ['revisions']" in proc.stdout
        assert "verdict" not in proc.stdout.split("REFERENCE RUN FAILED:")[1]
    else:
        assert proc.returncode == 0, proc.stdout[-2000:]


def test_export_reloads_to_the_fit(run_dir):
    path, _ = run_dir
    export = json.loads((path / "export_check.json").read_text())
    assert export["passed"]
    assert export["full_pose_status"] == "pass"
    assert export["n_samples"] == 221
    assert [s["n_samples"] for s in export["sessions"].values()] == [37, 62, 63, 59]
    for key in ("urdf", "pal"):
        for metric in ("max_position", "max_orientation"):
            field = f"{key}_{metric}"
            assert export[field] <= 1e-9
            # Vectorized and individual norms can round differently on Linux.
            session_max = max(s[field] for s in export["sessions"].values())
            assert session_max <= 1e-9
            assert export[field] == pytest.approx(session_max, rel=1e-14, abs=0)
    assert export["other_changes"] == []
    verdict = json.loads((path / "verdict.json").read_text())
    assert verdict["stages"]["export"] == "pass"
    assert verdict["stages"]["solver"] == "pass"


def test_reports_gauge_and_corrections(run_dir):
    path, _ = run_dir
    c = json.loads((path / "corrections.json").read_text())
    assert c["calibration_level"] == "joint_offset"
    assert c["gauge"]["absorbed_by_frames"] == [
        "offsetPZ_torso_lift_joint",
        "offsetRZ_arm_1_joint",
    ]
    assert set(c["gauge"]["estimated_frames"]) >= {"base_px", "pEEx_1"}
    assert set(c["identifiable"]) == {f"offsetRZ_arm_{i}_joint" for i in range(2, 7)}
    assert c["solver"]["success"]


def test_heldout_matches_the_protocol(run_dir):
    path, _ = run_dir
    heldout = json.loads((path / "heldout.json").read_text())
    sys.path.insert(0, str(ROOT))
    cwd = os.getcwd()
    os.chdir(TIAGO)
    try:
        from examples.tiago import heldout_protocol as hp

        calib = hp.fit("joint_offset")
        for role, name in hp.SETS:
            expected = hp.component_errors(calib, hp.MOCAP / name)
            assert heldout[name]["role"] == role
            np.testing.assert_allclose(
                heldout[name]["rmse_mm"], expected["rmse"], rtol=1e-6
            )
    finally:
        os.chdir(cwd)


def test_refuses_inputs_outside_the_frozen_protocol():
    """A held-out session used as validation data is a protocol mismatch."""
    from types import SimpleNamespace

    sys.path.insert(0, str(ROOT))
    from examples.tiago import reference_run as rr

    mocap = "data/calibration/mocap/"
    ok = {
        "data_file": mocap + "qualisys_2021-11-30_static_postures.csv",
        "validation_data_file": mocap + "qualisys_2021-11-26_static_postures.csv",
    }
    rr.check_protocol(SimpleNamespace(calib_config=ok))
    swapped = dict(
        ok, validation_data_file=mocap + "qualisys_2021-11-30-1403_static_postures.csv"
    )
    with pytest.raises(ValueError, match="validation_data_file"):
        rr.check_protocol(SimpleNamespace(calib_config=swapped))


def test_failed_fit_writes_no_export(tmp_path, monkeypatch, capsys):
    """A fit whose solver fails is refused by the core (figaroh-plus#182):
    no URDF or PAL file, an ``export`` stage recorded failed, exit 1 (#124)."""
    from figaroh.calibration import estimation

    sys.path.insert(0, str(ROOT))
    from examples.tiago import reference_run as rr

    real = estimation.least_squares

    def not_converged(*args, **kwargs):
        result = real(*args, **kwargs)
        result.success = False
        result.message = "forced non-convergence"
        return result

    monkeypatch.setattr(estimation, "least_squares", not_converged)
    monkeypatch.setenv("MPLBACKEND", "Agg")
    monkeypatch.chdir(TIAGO)
    code = rr.main(["--root", str(tmp_path)])
    out = capsys.readouterr().out

    assert code == 1
    assert "export refused: the fit failed" in out
    (path,) = tmp_path.glob("*/calibration/*")
    for name in (
        "calibrated.urdf",
        "master_calibration.yaml",
        "master_calibration_conservative.yaml",
        "export_check.json",
    ):
        assert not (path / name).exists(), name
    assert (path / "heldout.json").is_file()
    assert json.loads((path / "corrections.json").read_text())["redistributed"] == {}
    verdict = json.loads((path / "verdict.json").read_text())
    assert verdict["stages"]["export"] == "fail"
    assert verdict["stages"]["solver"] == "fail"
