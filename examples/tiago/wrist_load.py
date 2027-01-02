"""TIAGo: load and bias of the wrist force/torque sensor (#304 in core).

Three real recordings of the arm in free motion, with a Hey5 hand below the
sensor. Nothing touches the hand, so the sensor reads only what it carries and
its own bias:

1. ``identify_sensor_load()`` finds both on ``calibration_slow``.
2. ``compensate_wrench()`` removes them from ``dynamic``, another session with the
   same hand. What remains should be small.
3. The same on ``calibration_weight``, where the hand holds a payload. What
   remains is the weight of the payload, which pulls the hand down.

The payload mass is also the difference between the loads of two recordings. The
sensor is its own reference here: nobody weighed the hand or the payload.

Run from examples/tiago: ``python wrist_load.py``.
"""

from __future__ import annotations

import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pandas as pd
import pinocchio as pin
from figaroh.identification import (
    SensorMotion,
    compensate_wrench,
    identify_sensor_load,
)

project_root = Path(__file__).parents[2]
if str(project_root) not in sys.path:
    sys.path.insert(0, str(project_root))

from examples.tiago.payload_check import (  # noqa: E402
    DATA,
    FT_FRAME,
    JOINTS,
    URDF,
    Recording,
    kinematics,
    lowpass,
)

CHANNELS = [f"wrist_ft_{kind}_{a}" for kind in ("force", "torque") for a in "XYZ"]
#: The sensor reads the wrench that the hand applies to it: with the opposite
#: direction the force residual is about ten times larger.
DIRECTION = "load_on_sensor"
#: One sample per 0.25 s: the signals are low-passed at 2 Hz, and the reported
#: uncertainty assumes independent samples.
STRIDE = 25
#: Samples left out at both ends, where the filter is not reliable.
EDGE = 100


def load(name: str, robot) -> tuple[SensorMotion, np.ndarray]:
    """Motion of the sensor and what it reads, filtered alike and thinned."""
    recording = Recording.load(DATA / name)
    wrench = pd.read_csv(DATA / name / "tiago_wrist_ft.csv")[CHANNELS]
    wrench = lowpass(wrench.to_numpy(float), recording.t)
    keep = slice(EDGE, -EDGE, STRIDE)
    q, dq, ddq = (x[keep] for x in kinematics(recording))
    motion = SensorMotion.from_joints(robot, FT_FRAME, JOINTS, q, dq, ddq)
    return motion, wrench[keep]


def payload_mass(contact, motion: SensorMotion) -> float:
    """Mass whose weight is closest to the remaining force."""
    g = motion.gravity
    return float(np.sum(contact.wrench[:, :3] * g) / np.sum(g * g))


def run(direction: str = DIRECTION) -> dict:
    model = pin.buildModelFromUrdf(str(URDF))
    robot = SimpleNamespace(model=model, q0=pin.neutral(model))
    data = {
        name: load(name, robot)
        for name in ("calibration_slow", "dynamic", "calibration_weight")
    }
    loads = {
        name: identify_sensor_load(*recording, direction=direction)
        for name, recording in data.items()
    }
    hand = loads["calibration_slow"]
    remaining = {
        name: compensate_wrench(hand, *data[name])
        for name in ("dynamic", "calibration_weight")
    }
    return {
        "loads": loads,
        "remaining": remaining,
        "payload_from_contact": payload_mass(
            remaining["calibration_weight"], data["calibration_weight"][0]
        ),
        "payload_from_difference": (
            loads["calibration_weight"].parameter("m_load").estimate
            - loads["dynamic"].parameter("m_load").estimate
        ),
    }


def main() -> int:
    out = run()
    print("TIAGo wrist force/torque sensor: load and bias")
    for name, result in out["loads"].items():
        if not result.valid:
            print(f"  {name}: {result.status}: {result.status_reason}")
            return 1
        mass = result.parameter("m_load")
        centre = [result.parameter(f"c{a}_load").estimate for a in "xyz"]
        bias = [result.parameter(f"bias_f{a}").estimate for a in "xyz"]
        print(
            f"  {name:<20} mass {mass.estimate:.3f} ± {mass.std:.3f} kg   "
            f"centre {np.round(centre, 4)} m   force bias {np.round(bias, 2)} N"
        )
    print("  After removing the load and bias of calibration_slow:")
    for name, contact in out["remaining"].items():
        rms = np.sqrt(np.mean(contact.wrench**2, axis=0))
        print(f"  {name:<20} RMS {np.round(rms[:3], 2)} N, {np.round(rms[3:], 3)} N·m")
    print(
        f"  Payload: {out['payload_from_contact']:.3f} kg from the remaining force, "
        f"{out['payload_from_difference']:.3f} kg from the difference of the loads"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
