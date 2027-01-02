"""Load and bias of the TIAGo wrist force/torque sensor (figaroh-plus#304)."""

import numpy as np
import pytest

pytest.importorskip("figaroh.identification.force_torque")

from examples.tiago import wrist_load  # noqa: E402


@pytest.fixture(scope="module")
def out():
    return wrist_load.run()


def test_two_sessions_give_the_same_hand(out):
    """The D2 audit found 0.794 kg below the sensor, from the forces only."""
    slow, dynamic = (out["loads"][k] for k in ("calibration_slow", "dynamic"))
    assert slow.valid and dynamic.valid
    for result in (slow, dynamic):
        assert result.parameter("m_load").estimate == pytest.approx(0.794, abs=0.01)
    for axis in "xyz":
        centres = [r.parameter(f"c{axis}_load").estimate for r in (slow, dynamic)]
        assert centres[0] == pytest.approx(centres[1], abs=0.001)


def test_little_remains_without_contact(out):
    wrench = out["remaining"]["dynamic"].wrench
    rms = np.sqrt(np.mean(wrench**2, axis=0))
    assert np.all(rms[:3] < 0.6)  # N, for a hand of 7.8 N
    assert np.all(rms[3:] < 0.03)  # N·m


def test_the_payload_pulls_the_hand_down(out):
    """The audit's payload is 0.473 kg; the bias drifts by 0.3 N (0.03 kg)."""
    assert out["payload_from_difference"] == pytest.approx(0.473, abs=0.01)
    assert out["payload_from_contact"] == pytest.approx(0.473, abs=0.04)


def test_the_other_direction_does_not_fit(out):
    def residual(result):
        stage = next(s for s in result.stages if s.stage == "fit")
        return stage.metrics["residual_rms_fx"]["value"]

    other = wrist_load.run("sensor_on_load")["loads"]["calibration_slow"]
    assert residual(other) > 5 * residual(out["loads"]["calibration_slow"])
