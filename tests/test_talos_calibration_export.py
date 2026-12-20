"""Serialized full-body model checks for the TALOS upper-body workflow."""

import json
import sys
from pathlib import Path

import pytest
import yaml

from examples import calibration_export as exports
from examples.talos import calibration_upperbody as cli


@pytest.mark.slow
def test_upper_body_saved_poses_and_independent_damage(monkeypatch, tmp_path, capsys):
    """Reuse the actual solved model across both negative checks."""
    monkeypatch.chdir(Path(cli.__file__).parent)
    monkeypatch.setattr(cli, "DATA_DIR", str(tmp_path))
    compute = exports.compute_run_dir
    monkeypatch.setattr(
        exports, "compute_run_dir", lambda fit: compute(fit, root=tmp_path)
    )
    finish = cli.finish_calibration
    fits = []

    def capture(fit, *args, **kwargs):
        fits.append(fit)
        return finish(fit, *args, **kwargs)

    monkeypatch.setattr(cli, "finish_calibration", capture)
    nominal = Path("urdf/talos_full_v2.urdf")
    original = nominal.read_bytes()
    out = tmp_path / "corrected.urdf"
    monkeypatch.setattr(
        sys,
        "argv",
        [
            "calibration_upperbody.py",
            "--no-plot",
            "--no-html-report",
            "--output",
            str(out),
        ],
    )
    cli.main()
    (fit,) = fits
    assert fit.q_measured.shape == (61, 32)
    assert "Export fidelity: PASS" in capsys.readouterr().out
    (path,) = tmp_path.glob("*/calibration/*/stages.json")
    (stage,) = [
        s for s in json.loads(path.read_text())["stages"] if s["stage"] == "export"
    ]
    assert stage["status"] == "ok"
    for artifact in ("urdf", "pal"):
        for metric in ("position", "orientation"):
            assert stage["metrics"][f"{artifact}_max_{metric}"]["value"] <= 1e-9
    pal = path.parent / "master_calibration.yaml"
    data = yaml.safe_load(pal.read_text())
    data["robot_state_publisher"]["geometric_calibration"] = {}
    pal.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError, match="Export fidelity: FAIL"):
        exports._verify(fit, nominal, out, pal)
    assert next(s for s in fit.stages if s.stage == "export").reason.endswith("pal")
    out.write_bytes(original)
    with pytest.raises(ValueError, match="Export fidelity: FAIL"):
        exports._verify(fit, nominal, out, None)
    assert nominal.read_bytes() == original


def test_nominal_model_cannot_be_overwritten(tmp_path):
    path = tmp_path / "nominal.urdf"
    path.write_text("<robot/>")
    alias = tmp_path / "alias.urdf"
    alias.symlink_to(path)
    with pytest.raises(ValueError, match="overwrite nominal"):
        cli.export_with_verification({}, path, output_path=alias)
    assert path.read_text() == "<robot/>"
