"""Calibrate and identify the UR10 from arrays, without a subclass (#217).

Both functions take the data as arrays and return the same result type. The
settings come from the UR10 configuration file here; a dictionary with the same
keys works too. Nothing is written.

The two data sets are of different arms: measured hand-eye poses for the
calibration, and a simulated motion for the identification. The calibration is
therefore not applied before the identification. For one arm, do that with
``identify(calibrated_model(robot, calibration), ...)``.

The numbers differ slightly from ``calibration.py`` and ``identification.py``:
those weight orientations differently and fit every sample.

Usage (from ``examples/ur10``)::

    python script_api.py
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pandas as pd
from figaroh.calibration import calibrate
from figaroh.data import PoseObservations, TrajectoryData
from figaroh.identification import identify
from figaroh.results import EstimationResult
from figaroh.tools.robot import load_robot
from figaroh.utils.config_parser import parse_configuration

HERE = Path(__file__).resolve().parent
JOINTS = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]


def poses() -> PoseObservations:
    """The measured hand-eye poses."""
    table = pd.read_csv(HERE / "data/calibration.csv")
    pose = table[["x1", "y1", "z1", "phix1", "phiy1", "phiz1"]].to_numpy()
    return PoseObservations(
        joint_names=JOINTS,
        q=table[JOINTS].to_numpy(),
        values=pose[:, None, :],  # postures, points, components
        point_names=("camera",),
        measurability=[[1, 1, 1, 1, 1, 1]],
    )


def motion(split: str) -> TrajectoryData:
    """The simulated motion ``train`` or ``validation``."""
    table = pd.read_csv(HERE / f"data/truth/{split}.csv")
    t = table["t"].to_numpy()
    q = table[[f"q{i}" for i in range(6)]].to_numpy()
    # given here because core derives poor ones at the ends of a recording
    dq = np.gradient(q, t, axis=0)
    return TrajectoryData(
        t=t,
        joint_names=JOINTS,
        q=q,
        dq=dq,
        ddq=np.gradient(dq, t, axis=0),
        effort=table[[f"tau{i}" for i in range(1, 7)]].to_numpy(),
        effort_kind="joint_torque",
        effort_unit="N·m",
    )


def run() -> tuple[EstimationResult, EstimationResult]:
    robot = load_robot(
        str(HERE / "urdf/ur10_robot.urdf"),
        package_dirs=str(HERE.parents[1] / "models"),
        load_by_urdf=True,
    )
    settings = parse_configuration(str(HERE / "config/ur10_unified_config.yaml"))
    calibration = calibrate(robot, poses(), settings)
    identification = identify(
        robot, motion("train"), settings, validation=motion("validation")
    )
    return calibration, identification


def main() -> int:
    results = run()
    for result in results:
        print(f"\n{result.task}: {result.status}")
        for stage in result.stages:
            print(f"  {stage.stage}: {stage.status}, {stage.reason}")
        for metric in result.quality:
            if np.isscalar(metric.value):
                print(f"  {metric.name}: {metric.value:.4g} {metric.unit or ''}")
        for p in result.parameters:
            if p.estimate is not None and p.std is not None:
                print(f"  {p.name}: {p.estimate:.5g} ± {p.std:.2g} {p.unit}")
    return 0 if all(result.valid for result in results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
