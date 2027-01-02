"""Payload of a simulated UR10 (figaroh-plus#303)."""

import pytest

pytest.importorskip("figaroh.identification.payload")

from examples.ur10 import payload  # noqa: E402


@pytest.fixture(scope="module")
def results():
    return payload.run()


def _found(result):
    return {p.name: p for p in result.parameters}


@pytest.mark.parametrize(
    "recording", ["one recording", "same motion twice", "postures at rest"]
)
def test_the_known_load_is_found(results, recording):
    assert results[recording].valid
    found = _found(results[recording])
    for name, true in payload.truth().items():
        if recording == "postures at rest" and name.startswith("Ic"):
            assert found[name].estimate is None and found[name].estimate_reason
        else:
            assert abs(found[name].estimate - true) < 4 * found[name].std, name


def test_a_second_recording_removes_the_error_of_the_robot_model(results):
    error = {
        name: abs(_found(result)["m_payload"].estimate - payload.MASS)
        for name, result in results.items()
    }
    assert error["same motion twice"] < 0.005
    assert error["same motion twice"] < 0.2 * error["one recording"]
