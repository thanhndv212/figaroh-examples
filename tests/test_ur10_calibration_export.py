"""UR10 CLI checks on the recorded hand-eye calibration."""

import json
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml

from examples import calibration_export as exports
from examples.ur10 import calibration as cli


@pytest.fixture
def run(tmp_path, monkeypatch):
    monkeypatch.chdir(Path(cli.__file__).parent)
    monkeypatch.setattr(cli, "DATA_DIR", str(tmp_path))
    compute = exports.compute_run_dir
    monkeypatch.setattr(
        exports, "compute_run_dir", lambda fit: compute(fit, root=tmp_path)
    )

    def invoke(*args):
        monkeypatch.setattr(
            sys,
            "argv",
            [
                "calibration.py",
                "--no-plot",
                "--no-html-report",
                "--output",
                str(tmp_path / "out.urdf"),
                *args,
            ],
        )
        cli.main()

    return invoke


def export_stage(root):
    (path,) = root.glob("*/calibration/*/stages.json")
    (stage,) = [
        s for s in json.loads(path.read_text())["stages"] if s["stage"] == "export"
    ]
    return stage


def test_recorded_poses_and_saved_update(run, tmp_path, capsys):
    nominal = Path("urdf/ur10_robot.urdf")
    original = nominal.read_bytes()
    run()
    output = capsys.readouterr().out
    assert "Correction magnitude" in output
    assert "Export fidelity against fitted FK (23 postures)" in output
    stage = export_stage(tmp_path)
    assert stage["status"] == "ok"
    for artifact in ("urdf", "pal"):
        for metric in ("position", "orientation"):
            assert stage["metrics"][f"{artifact}_max_{metric}"]["value"] <= 1e-9
    (saved,) = tmp_path.glob("*.npz")
    with np.load(saved) as data:
        assert {"base_px", "pEEx_1", "phiEEx_1"} <= set(data["export_names"])
    first = (tmp_path / "out.urdf").read_bytes()
    run("--update-model", "--model", str(saved))
    assert "NOT_EVALUATED" in capsys.readouterr().out
    assert first == (tmp_path / "out.urdf").read_bytes()
    assert nominal.read_bytes() == original


@pytest.mark.parametrize("corrupt", ["pal", "urdf"])
def test_damage_fails_archive_and_exit(run, tmp_path, monkeypatch, corrupt):
    write = exports.export_geometric_calibration_yaml
    if corrupt == "pal":

        def damage(fit, path, **kwargs):
            write(fit, path, **kwargs)
            if "min_sigma" not in kwargs:
                data = yaml.safe_load(Path(path).read_text())
                offsets = data["robot_state_publisher"]["geometric_calibration"]
                offsets[next(iter(offsets))] += 0.02
                Path(path).write_text(yaml.safe_dump(data))

        monkeypatch.setattr(exports, "export_geometric_calibration_yaml", damage)
        flags = []
    else:

        def omit(nominal, params, *, output_path, **kwargs):
            Path(output_path).write_bytes(Path(nominal).read_bytes())
            return output_path

        monkeypatch.setattr(exports, "export_urdf", omit)
        flags = ["--no-geometric-calibration-yaml"]
    with pytest.raises(SystemExit) as exc:
        run(*flags)
    assert exc.value.code == 1
    stage = export_stage(tmp_path)
    assert stage["status"] == "failed"
    assert corrupt in stage["reason"]
    if corrupt == "pal":
        assert stage["metrics"]["urdf_max_position"]["value"] < 1e-9
    else:
        assert "pal_max_position" not in stage["metrics"]


def test_calibrate_only_skips_both_files(run, tmp_path):
    run("--calibrate-only")
    assert list(tmp_path.glob("*.npz"))
    assert not list(tmp_path.rglob("*.urdf"))
    assert not list(tmp_path.rglob("master_calibration*.yaml"))
    assert not list(tmp_path.rglob("ur_kinematics.yaml"))


def test_ur_kinematics_file(run, tmp_path, capsys):
    pytest.importorskip("figaroh.tools.ur_kinematics_export")
    run("--no-geometric-calibration-yaml")
    assert "UR kinematics max position" in capsys.readouterr().out
    stage = export_stage(tmp_path)
    assert stage["status"] == "ok"
    for metric in ("position", "orientation"):
        assert stage["metrics"][f"ur_max_{metric}"]["value"] <= 1e-9
    (path,) = tmp_path.rglob("ur_kinematics.yaml")
    written = yaml.safe_load(path.read_text())["kinematics"]
    nominal = yaml.safe_load(Path(cli.NOMINAL_KINEMATICS).read_text())["kinematics"]
    assert written["hash"] == nominal["hash"]
    assert written["forearm"] != nominal["forearm"]


def test_damaged_ur_kinematics_fails(run, tmp_path, monkeypatch):
    pytest.importorskip("figaroh.tools.ur_kinematics_export")

    def copy_input(fit, path, *, nominal_kinematics, **kwargs):
        Path(path).write_bytes(Path(nominal_kinematics).read_bytes())

    monkeypatch.setattr(exports, "export_ur_kinematics_yaml", copy_input)
    with pytest.raises(SystemExit) as exc:
        run("--no-geometric-calibration-yaml")
    assert exc.value.code == 1
    stage = export_stage(tmp_path)
    assert stage["status"] == "failed"
    assert "ur" in stage["reason"]
    assert stage["metrics"]["urdf_max_position"]["value"] < 1e-9


def test_core_before_15_skips_the_ur_file(run, tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(exports, "export_ur_kinematics_yaml", None)
    run()
    assert "requires figaroh >= 1.5" in capsys.readouterr().out
    assert export_stage(tmp_path)["status"] == "ok"
    assert not list(tmp_path.rglob("ur_kinematics.yaml"))


@pytest.mark.parametrize(
    "flags, expected",
    [
        ([], cli.NOMINAL_KINEMATICS),
        (["--no-ur-kinematics"], None),
        (["--urdf", "other.urdf"], None),
        (["--urdf", "other.urdf", "--ur-kinematics", "mine.yaml"], "mine.yaml"),
    ],
)
def test_ur_kinematics_input(monkeypatch, flags, expected):
    monkeypatch.chdir(Path(cli.__file__).parent)
    monkeypatch.setattr(sys, "argv", ["calibration.py", *flags])
    assert cli.parse_args().ur_kinematics == expected


def test_core_130_and_legacy_results(tmp_path, monkeypatch, capsys):
    from types import SimpleNamespace

    monkeypatch.delattr(
        exports.export_validation, "verify_calibration_export", raising=False
    )
    fit = SimpleNamespace()
    exports._verify(fit, "robot.urdf", "saved.urdf", None)
    assert fit.stages[-1].status == "not_run"
    assert "NOT_EVALUATED" in capsys.readouterr().out
    path = tmp_path / "old.npz"
    np.savez(path, result=[0.1], param_names=["base_px"])
    assert exports.saved_parameters(path) == {"base_px": 0.1}
