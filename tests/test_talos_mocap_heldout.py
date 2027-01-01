"""TALOS torso-arm mocap study on the real runs (#172).

Slow: the k-fold plan, the selection and every model's held-out errors on
the shipped 2022-03-15 runs against ``golden/talos_mocap.json`` (rel 1e-4
plus abs 1e-3, the golden stores 3 decimals). The config's estimation method
is the model the k-fold plan selected, never one chosen on the confirmation
run.

Regenerate the golden from examples/talos with::

    python mocap_heldout.py --json ../../tests/golden/talos_mocap.json
"""

import json
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
GOLDEN = json.loads((ROOT / "tests/golden/talos_mocap.json").read_text())

pytest.importorskip("pinocchio")

from examples.talos import mocap_heldout as mh  # noqa: E402

APPROX = dict(rel=1e-4, abs=1e-3)


def test_golden_is_the_frozen_protocol():
    assert GOLDEN["protocol"] == mh.PLAN.protocol
    assert GOLDEN["primary_metric"] == mh.PRIMARY_METRIC
    assert GOLDEN["kfold_metric"] == mh.KFOLD_METRIC
    assert set(GOLDEN["models"]) == set(mh.MODELS)


def test_config_method_is_the_kfold_selection():
    """The configured reference model is the golden's k-fold selection."""
    params = yaml.safe_load(mh.CONFIG.read_text())["tasks"]["calibration"][
        "parameters"]
    level, _, est = mh.MODELS[GOLDEN["selected"]]
    assert params["calibration_level"] == level
    assert params["estimation"]["method"] == est["method"]


@pytest.fixture(scope="module")
def got():
    return mh.snapshot(mh.run_kfold(), mh.run())


@pytest.mark.slow
def test_selection_matches_the_golden(got):
    assert got["selected"] == GOLDEN["selected"]
    for m in mh.MODELS:
        assert got["selection_scores"][m] == pytest.approx(
            GOLDEN["selection_scores"][m], **APPROX), m


@pytest.mark.slow
@pytest.mark.parametrize("model", list(GOLDEN["models"]))
def test_matches_golden(got, model):
    g, r = GOLDEN["models"][model], got["models"][model]
    assert r["n_params"] == g["n_params"]
    assert r["n_joint_params"] == g["n_joint_params"]
    for k, v in g.items():
        if isinstance(v, float):
            assert r[k] == pytest.approx(v, **APPROX), k
    for name, gs in g["sets"].items():
        e = r["sets"][name]
        for k in ("role", "n", "n_flipped", "dropped_rows", "flip_rows"):
            assert e[k] == gs[k], (name, k)
        for k, v in gs.items():
            if isinstance(v, float):
                assert e[k] == pytest.approx(v, **APPROX), (name, k)
        for s, gv in gs["strata"].items():
            assert e["strata"][s]["n"] == gv["n"]
            if gv["rmse"] is not None:
                assert e["strata"][s]["rmse"] == pytest.approx(gv["rmse"], **APPROX)


@pytest.mark.slow
def test_structural_fits_match_those_from_the_baseline_frames():
    """Started from core's closed-form frame guess or from the baseline's fitted
    frames, the structural fits are the same. Before core #368 the guess led
    them to a wrong basin, above the frames-only fit in training."""
    g = GOLDEN["models"]
    frames = mh.fitted_params(mh.fit_model(mh.BASELINE))
    for label in ("joint_offset", "full_params"):
        golden = g[label]["train_pos_rmse_mm"]
        assert golden < g[mh.BASELINE]["train_pos_rmse_mm"] / 2, label
        e = mh.training_errors(mh.warm_started(label, frames))
        assert e["pos_rmse_mm"] == pytest.approx(golden, rel=1e-3, abs=2e-3), label
