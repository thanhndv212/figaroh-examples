"""TIAGo mocap calibration: exported URDF and PAL file check (#28).

Fits the reference (``joint_offset``) and ``full_params`` on the training
session, as the held-out protocol does (#27), then:

- writes the URDF (``export_urdf`` with ``joint_corrections()``) and the PAL
  full, unfiltered PAL YAML against the nominal URDF;
- verifies saved files against calibrated FK on all four sessions;
- checks that the exported URDF differs from the nominal one only in the
  corrected joints' ``<origin>``, so links, inertias, sensors and the
  nominal file are kept;
- records what is identified (the fitted parameters) and what is
  redistributed (the corrections written to the URDF/PAL file).

Results are in docs/development/tiago-calibration-export.md and checked by
tests/test_tiago_export_check.py. Nothing is applied to a robot. Run from
examples/tiago.
"""

from __future__ import annotations

import hashlib
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pandas as pd
import yaml
import pinocchio as pin

project_root = Path(__file__).parents[2]
if str(project_root) not in sys.path:
    sys.path.insert(0, str(project_root))

from figaroh.tools.stages import record_stage  # noqa: E402
from figaroh.tools.geometric_calibration_export import (  # noqa: E402
    export_geometric_calibration_yaml,
)
from figaroh.tools.urdf_exporter import export_urdf  # noqa: E402

from examples.tiago.export_fidelity import (  # noqa: E402
    TOLERANCE_M,
    TOLERANCE_RAD,
    verify_files,
)
from examples.tiago.heldout_protocol import (  # noqa: E402
    JOINTS,
    MOCAP,
    SETS,
    URDF,
    fit,
)

LEVELS = ["joint_offset", "full_params"]


def session_postures(model, path: Path) -> np.ndarray:
    df = pd.read_csv(path)
    q = np.tile(pin.neutral(model), (len(df), 1))
    for j in JOINTS:
        q[:, model.joints[model.getJointId(j)].idx_q] = df[j].to_numpy()
    return q


def changed_elements(nominal: Path, exported: Path) -> dict:
    """``{"joints": [...], "other": [...]}``: what differs between the files.

    Joints whose ``<origin>`` changed numerically (the exporter rewrites the
    numbers of every joint it touches, including zero corrections), and any
    other difference (an element added, removed or changed outside a joint
    origin).
    """

    def signature(elem):
        attrib = dict(elem.attrib)
        if elem.tag == "origin":  # compare numbers, not their formatting
            for k in ("xyz", "rpy"):
                attrib[k] = tuple(
                    np.round([float(v) for v in attrib.get(k, "0 0 0").split()], 12)
                )
        return (elem.tag, tuple(sorted(attrib.items())), (elem.text or "").strip())

    a, b = ET.parse(str(nominal)).getroot(), ET.parse(str(exported)).getroot()
    joints, other = [], []
    if len(a) != len(b):
        other.append("number of top-level elements")
    for ea, eb in zip(a, b):
        name = ea.get("name")
        if ea.tag != eb.tag or name != eb.get("name"):
            other.append(f"{ea.tag} {name} vs {eb.tag} {eb.get('name')}")
            continue
        origin_changed = False
        sa, sb = list(ea.iter()), list(eb.iter())
        if len(sa) != len(sb):
            other.append(f"{ea.tag} {name}: children")
            continue
        for xa, xb in zip(sa, sb):
            if signature(xa) == signature(xb):
                continue
            if ea.tag == "joint" and xa.tag == "origin" and xb.tag == "origin":
                origin_changed = True
            else:
                other.append(f"{ea.tag} {name}: {xa.tag}")
        if origin_changed:
            joints.append(name)
    return {"joints": joints, "other": other}


def verify_sessions(calib, urdf_out, pal_out):
    """Check all postures once so the core records a single export verdict."""
    sessions = {name: session_postures(calib.model, MOCAP / name) for _, name in SETS}
    result = verify_files(
        calib,
        URDF,
        urdf_out,
        pal_out,
        configurations=np.concatenate(list(sessions.values())),
    )
    changed = changed_elements(URDF, urdf_out)
    if result is None:
        from examples.tiago._legacy_export import measured_components

        print(
            "Full pose verification NOT_EVALUATED (requires core #287). "
            "Checking measured marker components only."
        )
        report = measured_components(
            calib, URDF, urdf_out, pal_corrections(pal_out), sessions, TOLERANCE_M
        )
    else:
        report = {
            "full_pose_status": "pass" if result.passed else "fail",
            "passed": result.passed,
            "n_samples": result.n_samples,
            "tolerance_rad": TOLERANCE_RAD,
            "sessions": {},
        }
        # The core returns one delta per marker in posture-major order.
        start = 0
        for name, q in sessions.items():
            stop = start + len(q) * calib.calib_config["NbMarkers"]
            row = {"n_samples": len(q)}
            for key, artifact in (("urdf", result.urdf), ("pal", result.pal)):
                deltas = artifact.per_sample[start:stop]
                row[key + "_max_position"] = max(d.position_error() for d in deltas)
                row[key + "_max_orientation"] = max(
                    d.orientation_error() for d in deltas
                )
            report["sessions"][name] = row
            start = stop
        for key, artifact in (("urdf", result.urdf), ("pal", result.pal)):
            report[key + "_max_position"] = artifact.max_position
            report[key + "_max_orientation"] = artifact.max_orientation
    report.update(
        tolerance_m=TOLERANCE_M,
        changed_joints=changed["joints"],
        other_changes=changed["other"],
    )
    if changed["other"]:
        report["passed"] = False
        record_stage(
            calib,
            "export",
            "failed",
            "Unexpected URDF changes",
            artifacts=[str(urdf_out), str(pal_out)],
        )
    return report


def pal_corrections(path):
    return yaml.safe_load(path.read_text())["robot_state_publisher"][
        "geometric_calibration"
    ]


def print_export(report):
    if "sessions" in report:
        print(
            f"Export verification against calibrated FK across {report['n_samples']} "
            f"postures in {len(report['sessions'])} sessions"
        )
        for key in ("urdf", "pal"):
            print(
                f"  {key.upper()} max position {report[key + '_max_position']:.3e} m, "
                f"max orientation {report[key + '_max_orientation']:.3e} rad"
            )
    else:
        print(f"Legacy maximum component difference {report['worst_m']:.3e} m")
    print("Export check", "PASS" if report["passed"] else "FAIL")


def check(level: str) -> dict:
    calib = fit(level)
    cfg = calib.calib_config
    corrections = calib.joint_corrections()
    frames = calib.metrology_frames()
    digest = hashlib.sha256(URDF.read_bytes()).hexdigest()
    with tempfile.TemporaryDirectory() as tmp:
        urdf_out = Path(tmp) / "exported.urdf"
        export_urdf(str(URDF), corrections, output_path=str(urdf_out))
        pal_out = Path(tmp) / "master_calibration.yaml"
        export_geometric_calibration_yaml(calib, str(pal_out), nominal_urdf=str(URDF))
        report = verify_sessions(calib, urdf_out, pal_out)
        gc = pal_corrections(pal_out)
        changed = {"joints": report["changed_joints"], "other": report["other_changes"]}
    fitted = {
        n: (float(v), float(s))
        for n, v, s in zip(cfg["param_name"], calib.LM_result.x, calib.std_dev)
        if n not in frames
    }
    return {
        "level": level,
        "fitted": fitted,
        "absorbed": list(cfg.get("absorbed_param_name", [])),
        "corrections": corrections,
        "frames": frames,
        "pal": gc,
        "verification": report,
        "changed": changed,
        "nominal_unchanged": hashlib.sha256(URDF.read_bytes()).hexdigest() == digest,
    }


def main() -> int:
    passed = True
    for level in LEVELS:
        r = check(level)
        print(f"\n== {level}")
        print(f"fitted joint parameters ({len(r['fitted'])}), mrad or mm:")
        for n, (v, s) in r["fitted"].items():
            print(f"  {n:28s} {v * 1e3:8.3f} ± {s * 1e3:.3f}")
        print(f"absorbed by the frames, not fitted: {r['absorbed']}")
        nonzero = {n: v for n, v in r["corrections"].items() if v != 0.0}
        print(f"written to URDF ({len(nonzero)} of {len(r['corrections'])} non-zero):")
        for n, v in nonzero.items():
            print(f"  {n:28s} {v * 1e3:8.3f}")
        print(f"PAL keys: {len(r['pal'])}")
        print("metrology frames (not in the URDF):")
        for n, v in r["frames"].items():
            print(f"  {n:12s} {v:9.5f}")
        print_export(r["verification"])
        passed &= r["verification"]["passed"] and r["nominal_unchanged"]
        print(f"URDF changes: origins of {r['changed']['joints']}")
        print(f"  other differences: {r['changed']['other'] or 'none'}")
        print(f"  nominal URDF unchanged: {r['nominal_unchanged']}")
    return int(not passed)


if __name__ == "__main__":
    sys.exit(main())
