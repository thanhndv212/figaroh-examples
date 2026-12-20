"""TIAGo exported URDF and PAL file (#28).

Runs examples/tiago/export_check.py on the shipped mocap sessions and checks
what docs/development/tiago-calibration-export.md records: the reloaded URDF
and the PAL-corrected URDF, with the metrology frames applied outside them,
predict what the calibrated model predicts on every session; only the
corrected joints' origins change; the nominal URDF is untouched.
"""

import json
import sys
from pathlib import Path

import pytest
import yaml

TIAGO = Path(__file__).resolve().parents[1] / "examples" / "tiago"
PARITY_M = 1e-9  # the exporter writes 12 significant digits


@pytest.fixture(scope="module", params=["joint_offset", "full_params"])
def result(request, monkeypatch_module):
    monkeypatch_module.chdir(TIAGO)
    sys.path.insert(0, str(TIAGO.parents[1]))
    from examples.tiago import export_check

    return export_check.check(request.param)


@pytest.fixture(scope="module")
def monkeypatch_module():
    mp = pytest.MonkeyPatch()
    yield mp
    mp.undo()


def test_urdf_and_pal_reproduce_the_calibrated_model(result):
    report = result["verification"]
    assert report["passed"]
    assert report["n_samples"] == 221
    assert len(report["sessions"]) == 4
    for session, row in report["sessions"].items():
        for key in ("urdf", "pal"):
            assert row[key + "_max_position"] <= PARITY_M, session
            assert row[key + "_max_orientation"] <= 1e-9, session


def test_only_corrected_joint_origins_change(result):
    assert result["changed"]["other"] == []
    corrected = {
        n.split("_", 1)[1] if n.startswith("offset") else n.split("_", 2)[2]
        for n, v in result["corrections"].items()
        if v != 0.0
    }
    assert set(result["changed"]["joints"]) == corrected
    assert result["nominal_unchanged"]


def test_identified_vs_written(result):
    """Frames stay out of the corrections; parameters the frames absorb are
    written as zero; the PAL file carries the same joints."""
    corrections, frames = result["corrections"], result["frames"]
    assert set(frames) == {
        "base_px",
        "base_py",
        "base_pz",
        "base_phix",
        "base_phiy",
        "base_phiz",
        "pEEx_1",
        "pEEy_1",
        "pEEz_1",
    }
    assert not set(frames) & set(corrections)
    pal_joints = {k.rsplit("_", 1)[0] + "_joint" for k in result["pal"]}
    assert pal_joints == set(result["changed"]["joints"])
    if result["level"] == "joint_offset":
        # no dependent groups: absorbed offsets are written as 0 (at
        # full_params an absorbed parameter can share another group, and
        # which are absorbed depends on the platform, figaroh-plus#113)
        for name in result["absorbed"]:
            assert abs(corrections.get(name, 0.0)) < 1e-9
        # one offset per joint: identified values are written unchanged
        for name, (value, _) in result["fitted"].items():
            assert corrections[name] == pytest.approx(value, abs=1e-12)
        assert result["fitted"]["offsetRZ_arm_5_joint"][0] == pytest.approx(
            -49.8e-3, abs=0.1e-3
        )


def test_reversed_offset_and_missing_file(tmp_path, monkeypatch):
    from examples.tiago import reference_run as rr
    from examples.tiago.export_check import verify_sessions

    monkeypatch.chdir(TIAGO)
    fit = rr._fit(None, None)
    offsets = fit.joint_corrections().copy()
    offsets["offsetRZ_arm_5_joint"] *= -1
    urdf = tmp_path / "reversed.urdf"
    pal = tmp_path / "full.yaml"
    rr.export_urdf(str(rr.URDF), offsets, output_path=str(urdf))
    rr.export_geometric_calibration_yaml(fit, str(pal), nominal_urdf=str(rr.URDF))
    report = verify_sessions(fit, urdf, pal)
    assert not report["passed"]
    assert report["urdf_max_position"] > PARITY_M
    assert report["pal_max_position"] < PARITY_M
    assert next(s for s in fit.stages if s.stage == "export").status == "failed"
    with pytest.raises(FileNotFoundError):
        verify_sessions(fit, urdf, tmp_path / "missing.yaml")


def test_corrupt_saved_pal_fails_cli_and_archive(tmp_path, monkeypatch, capsys):
    from examples.tiago import calibration as cli

    monkeypatch.chdir(TIAGO)
    monkeypatch.setattr(cli, "DATA_DIR", str(tmp_path))
    compute = cli.compute_run_dir
    monkeypatch.setattr(cli, "compute_run_dir", lambda fit: compute(fit, root=tmp_path))
    write = cli.export_geometric_calibration_yaml

    def corrupt(fit, path, **kwargs):
        write(fit, path, **kwargs)
        if Path(path).name == "master_calibration.yaml":
            data = yaml.safe_load(Path(path).read_text())
            corrections = data["robot_state_publisher"]["geometric_calibration"]
            corrections["arm_5_dx"] = 0.01
            Path(path).write_text(yaml.safe_dump(data))

    monkeypatch.setattr(cli, "export_geometric_calibration_yaml", corrupt)
    monkeypatch.setattr(
        sys,
        "argv",
        [
            "calibration.py",
            "--no-plot",
            "--no-html-report",
            "--output",
            str(tmp_path / "export.urdf"),
        ],
    )
    with pytest.raises(SystemExit) as exc:
        cli.main()
    assert exc.value.code == 1
    assert "Export fidelity: FAIL" in capsys.readouterr().out
    (path,) = tmp_path.glob("*/calibration/*/verdict.json")
    assert json.loads(path.read_text())["stages"]["export"] == "fail"


def test_calibrate_only_and_saved_update(tmp_path, monkeypatch, capsys):
    from examples.tiago import calibration as cli

    monkeypatch.chdir(TIAGO)
    monkeypatch.setattr(cli, "DATA_DIR", str(tmp_path))

    def unexpected(*args, **kwargs):
        pytest.fail("No full-pose check or PAL export expected")

    monkeypatch.setattr(cli, "verify_files", unexpected)
    monkeypatch.setattr(cli, "export_geometric_calibration_yaml", unexpected)
    monkeypatch.setattr(
        sys,
        "argv",
        [
            "calibration.py",
            "--calibrate-only",
            "--no-plot",
            "--no-html-report",
            "--no-archive",
            "--no-verify",
        ],
    )
    cli.main()
    (saved,) = tmp_path.glob("*.npz")
    out = tmp_path / "updated.urdf"
    monkeypatch.setattr(
        sys,
        "argv",
        [
            "calibration.py",
            "--update-model",
            "--model",
            str(saved),
            "--output",
            str(out),
        ],
    )
    cli.main()
    assert out.exists()
    assert "Export fidelity: NOT_EVALUATED" in capsys.readouterr().out


def test_first_session_failure_survives_later_passes(monkeypatch):
    from types import SimpleNamespace
    import numpy as np
    from examples.tiago import export_check as check

    fit = SimpleNamespace(model=None, calib_config={"NbMarkers": 1})
    monkeypatch.setattr(check, "session_postures", lambda *_: np.zeros((1, 1)))
    monkeypatch.setattr(
        check, "changed_elements", lambda *_: {"joints": [], "other": []}
    )

    def verify(*args, configurations):
        assert len(configurations) == 4
        good = SimpleNamespace(
            position_error=lambda: 0.0, orientation_error=lambda: 0.0
        )
        bad = SimpleNamespace(position_error=lambda: 0.0, orientation_error=lambda: 0.1)
        return SimpleNamespace(
            passed=False,
            n_samples=4,
            urdf=SimpleNamespace(
                max_position=0.0,
                max_orientation=0.1,
                per_sample=[bad, good, good, good],
            ),
            pal=SimpleNamespace(
                max_position=0.0, max_orientation=0.0, per_sample=[good] * 4
            ),
        )

    monkeypatch.setattr(check, "verify_files", verify)
    report = check.verify_sessions(fit, None, None)
    assert not report["passed"]
    assert [row["urdf_max_orientation"] for row in report["sessions"].values()] == [
        0.1,
        0,
        0,
        0,
    ]


def test_legacy_core_checks_measured_components(monkeypatch):
    from examples.tiago import export_check, export_fidelity

    monkeypatch.chdir(TIAGO)
    monkeypatch.delattr(
        export_fidelity.export_validation, "verify_calibration_export", raising=False
    )
    report = export_check.check("joint_offset")["verification"]
    assert report["full_pose_status"] == "not_evaluated"
    assert report["passed"] and report["worst_m"] < PARITY_M
    assert len(report["max_abs_difference_m"]) == 4
