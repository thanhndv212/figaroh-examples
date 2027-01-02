"""Identify only what the UR10 carries, with a known simulated load (#303 in core).

``identify_payload()`` holds the robot model fixed and estimates one body. The
data are simulated, so the answer is known: a second UR10, whose link masses
differ from the model by about 5 % and whose joints have friction, moves with and
without a load on ``tool0``. The motion is ``data/truth/validation.csv``; its
torques are not used.

Three ways to record are compared:

- ``one recording``: with the load only. Friction is fitted too.
- ``same motion twice``: without and with the load. The errors of the robot
  model and the friction are in both, and cancel.
- ``postures at rest``: the same postures twice, without moving. They give no
  inertia, and the result says so.

This is a simulation with one error pattern and one noise sequence. It shows the
use of the function, not the accuracy to expect on a real arm.

Usage (from ``examples/ur10``)::

    python payload.py
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pandas as pd
import pinocchio as pin
from figaroh.data import TrajectoryData
from figaroh.identification import identify_payload
from figaroh.results import EstimationResult
from figaroh.tools.robot import load_robot

HERE = Path(__file__).resolve().parent
FRAME = "tool0"

# The load, in tool0: mass [kg], centre of mass [m], inertia about it [kg·m²].
MASS = 2.0
CENTRE = np.array([0.02, -0.01, 0.08])
INERTIA = np.diag([0.006, 0.008, 0.004])

LINK_MASS_ERROR = 0.05  # relative, one standard deviation
VISCOUS = np.array([8.0, 8.0, 5.0, 1.0, 1.0, 0.5])  # N·m·s/rad
COULOMB = np.array([6.0, 6.0, 4.0, 1.0, 1.0, 0.5])  # N·m
NOISE = np.array([0.2, 0.2, 0.2, 0.05, 0.05, 0.05])  # N·m


def truth() -> dict[str, float]:
    """The values the function should find, with the names it gives them."""
    return {
        "m_payload": MASS,
        **dict(zip(("cx_payload", "cy_payload", "cz_payload"), CENTRE)),
        **dict(zip(("Icxx_payload", "Icyy_payload", "Iczz_payload"), np.diag(INERTIA))),
    }


def real_arm(model: pin.Model, rng: np.random.Generator) -> pin.Model:
    """A UR10 whose links are a little heavier or lighter than in the model."""
    arm = pin.Model(model)
    for i in range(1, arm.njoints):
        scale = 1 + LINK_MASS_ERROR * rng.standard_normal()
        arm.inertias[i] = pin.Inertia(
            scale * arm.inertias[i].mass,
            arm.inertias[i].lever,
            scale * arm.inertias[i].inertia,
        )
    return arm


def with_load(arm: pin.Model) -> pin.Model:
    """The same arm with the load fixed to ``tool0``."""
    loaded = pin.Model(arm)
    frame = loaded.frames[loaded.getFrameId(FRAME)]
    load = pin.Inertia(MASS, CENTRE, INERTIA)
    loaded.appendBodyToJoint(frame.parentJoint, load, frame.placement)
    return loaded


def record(
    arm: pin.Model,
    motion: pd.DataFrame,
    rng: np.random.Generator,
    *,
    static: bool = False,
) -> TrajectoryData:
    """Joint torques of ``arm`` on the motion, or at rest in its postures."""
    q, dq, ddq = (
        motion[[f"{name}{i}" for i in range(6)]].to_numpy()
        for name in ("q", "dq", "ddq")
    )
    if static:
        dq, ddq = np.zeros_like(q), np.zeros_like(q)
    data = arm.createData()
    torque = np.array([pin.rnea(arm, data, *row) for row in zip(q, dq, ddq)])
    torque += VISCOUS * dq + COULOMB * np.sign(dq)
    torque += NOISE * rng.standard_normal(torque.shape)
    return TrajectoryData(
        t=motion["t"].to_numpy(),
        joint_names=list(arm.names)[1:],
        q=q,
        dq=dq,
        ddq=ddq,
        effort=torque,
        effort_kind="joint_torque",
        effort_unit="N·m",
    )


def run(seed: int = 0) -> dict[str, EstimationResult]:
    robot = load_robot(
        str(HERE / "urdf/ur10_robot.urdf"),
        package_dirs=str(HERE.parents[1] / "models"),
        load_by_urdf=True,
    )
    motion = pd.read_csv(HERE / "data/truth/validation.csv")
    postures = motion.iloc[::40]
    rng = np.random.default_rng(seed)
    bare = real_arm(robot.model, rng)
    loaded = with_load(bare)
    recording = record(loaded, motion, rng)
    return {
        "one recording": identify_payload(
            robot,
            recording,
            FRAME,
            friction=("viscous", "coulomb", "offset"),
            effort_std=NOISE,
            link_mass_std=LINK_MASS_ERROR,
        ),
        "same motion twice": identify_payload(
            robot,
            recording,
            FRAME,
            unloaded=record(bare, motion, rng),
            effort_std=NOISE,
        ),
        "postures at rest": identify_payload(
            robot,
            record(loaded, postures, rng, static=True),
            FRAME,
            unloaded=record(bare, postures, rng, static=True),
            static=True,
            effort_std=NOISE,
        ),
    }


def main() -> int:
    results = run()
    for name, result in results.items():
        found = {p.name: p for p in result.parameters}
        print(f"\n{name}: {result.status}")
        for key, true in truth().items():
            p = found[key]
            if p.estimate is None:
                print(f"  {key}: no value, true {true:g} {p.unit}: {p.estimate_reason}")
            else:
                print(
                    f"  {key}: {p.estimate:.5f} ± {p.std:.2g}, true {true:g} {p.unit}"
                )
    return 0 if all(result.valid for result in results.values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())
