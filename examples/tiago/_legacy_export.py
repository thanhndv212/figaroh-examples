"""Measured marker components for cores without #287. Retire at the pin bump."""

import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pinocchio as pin

from figaroh.calibration.calibration_tools import calc_updated_fkm
from figaroh.tools.stages import record_stage

PAL_AXES = ["dx", "dy", "dz", "droll", "dpitch", "dyaw"]


def apply_pal(nominal: Path, geometric_calibration: dict, output: Path) -> Path:
    """Add PAL ``<joint>_<axis>`` deltas to the URDF origins' xyz/rpy.

    What PAL's robot_state_publisher is taken to do with
    ``master_calibration.yaml``; written here, not taken from the exporter.
    """
    tree = ET.parse(str(nominal))
    joints = {j.get("name"): j for j in tree.getroot().findall("joint")}
    for key, value in geometric_calibration.items():
        joint, axis = key.rsplit("_", 1)
        elem = joints[f"{joint}_joint"] if f"{joint}_joint" in joints else joints[joint]
        origin = elem.find("origin")
        if origin is None:
            origin = ET.SubElement(elem, "origin")
        xyz = [float(v) for v in origin.get("xyz", "0 0 0").split()]
        rpy = [float(v) for v in origin.get("rpy", "0 0 0").split()]
        i = PAL_AXES.index(axis)
        if i < 3:
            xyz[i] += value
        else:
            rpy[i - 3] += value
        origin.set("xyz", " ".join(repr(v) for v in xyz))
        origin.set("rpy", " ".join(repr(v) for v in rpy))
    tree.write(str(output))
    return output


def measured_components(calib, nominal, urdf_out, gc, sessions, tolerance):
    """Preserve the historical position-only check on figaroh 1.3.0."""
    cfg = calib.calib_config
    frames = calib.metrology_frames()
    with tempfile.TemporaryDirectory() as tmp:
        pal_out = apply_pal(nominal, gc, Path(tmp) / "pal.urdf")
        models = {
            "urdf": pin.buildModelFromUrdf(str(urdf_out)),
            "pal": pin.buildModelFromUrdf(str(pal_out)),
        }
    parity = {}
    for f, q in sessions.items():
        c = dict(cfg, NbSample=len(q))
        calibrated = calc_updated_fkm(
            calib.model, calib.model.createData(), calib.LM_result.x, q, c
        )
        fc = dict(c, param_name=list(frames))
        fv = np.array(list(frames.values()))
        parity[f] = {
            k: float(
                np.abs(
                    calc_updated_fkm(m, m.createData(), fv, q, fc) - calibrated
                ).max()
            )
            for k, m in models.items()
        }
    worst = max(v for pair in parity.values() for v in pair.values())
    passed = worst < tolerance
    record_stage(
        calib,
        "export",
        "ok" if passed else "failed",
        "Legacy measured components only. Full pose verification unavailable.",
        {"worst_reload_difference": (worst, "m")},
    )
    return {
        "max_abs_difference_m": parity,
        "worst_m": worst,
        "passed": passed,
        "full_pose_status": "not_evaluated",
    }
