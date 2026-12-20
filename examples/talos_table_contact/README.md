# TALOS table-contact example (whole-body plane calibration)

This folder implements **whole-body kinematic calibration of TALOS's
leg-torso-arm chains (both sides, sharing the torso) from repeated flush
contact with a single flat table** -- no external metrology at all: no
motion capture, no laser tracker, no camera. It is a from-scratch FIGAROH
port of the method
described in the project's own manuscript, *"Humanoid Robot Whole-body
Geometric Calibration with Embedded Sensors and a Single Plane"*
(internal, anonymized for review), which reduced cross-validated pose
error by a factor of 2.3 on a real TALOS unit using exactly this idea.

## The idea, in one paragraph

TALOS stands in quasi-static whole-body equilibrium on both feet while a
rigid, three-fingered gripper makes flush contact with a table at many
different spots. A flush touch pins down only 3 of the contact point's 6
pose degrees of freedom -- height above the table and the two in-plane
tilts (roll, pitch); where on the table it lands and its yaw about the
table's normal carry no information and are not modeled. Neither the
table's own pose nor the gripper's exact contact-point offset is known
in advance -- both are small corrections to a rough nominal setup,
identified *jointly* with the chain's joint-placement errors by driving
the predicted (height, roll, pitch) gap to its least-squares minimum
across every recorded posture. That's the whole method: there is no
externally measured "ground truth" pose anywhere in it.

See the accompanying engineering report for the full derivation, the
gap analysis against core FIGAROH, and the physical rig this is modeled
on (`agimus-demos/talos/calibration/contact` -- a separate ROS/HPP/
Stack-of-Tasks repo, not part of FIGAROH; see "What's not here" below).

## What's included

- `utils/talos_table_tools.py` -- `TalosTableContactCalibration`, a
  `figaroh.calibration.base_calibration.BaseCalibration` subclass. Reuses
  core FIGAROH, unmodified, for config loading and the QR-based
  identification of the chain's joint-placement errors (`calc_updated_fkm`,
  `calculate_base_kinematics_regressor`); replaces the measurement model
  entirely (`load_data_set`, `cost_function`) since there is no
  externally-measured target to load. Also exposes `solve_touch_ik`, a
  small damped-least-squares IK helper reused by the data generator, and
  `MultiChainCalibration`, which couples a left- and a right-chain
  instance so their shared torso joint-placement corrections are fit as
  one value (see "Two-chain coupling" below).
- `generate_synthetic_data.py` -- there is no real hardware CSV bundled
  with this example (see "What's not here"). This script instead builds
  a *known* ground truth (injected joint-placement errors, table pose,
  contact-frame offset) and solves IK for a batch of touch postures
  against it, so the true model's predicted gap is exactly zero at every
  recorded posture -- exactly as a real successful contact would be.
  That known ground truth is what makes the calibration verifiable.
  `build_two_chain_dataset` does the same for both chains at once,
  sharing one injected torso error and one physical table between them.
- `run_calibration.py` -- runs the calibration end-to-end against
  synthetic data and prints before/after gap metrics on both the training
  set and a held-out validation set, plus the recovered plane/contact-frame
  estimates.
- `run_calibration_real_data.py` -- runs the same calibration against
  **real hardware data** -- see "Real-hardware validation" below.
- `export_report.py` -- writes the YAML + HTML calibration-results
  report for `MultiChainCalibration` specifically (the single-chain case
  uses core FIGAROH's own `export_html_report`/
  `export_geometric_calibration_yaml` directly) -- see "Results report"
  below.
- `config/talos_table_left_config.yaml` / `talos_table_right_config.yaml`
  -- unified-format FIGAROH config for the left and right chains (see "What
  the config does not cover" below).
- `data/` -- a committed synthetic demo dataset (noiseless,
  `generate_synthetic_data.py`'s defaults) so `run_calibration.py` has
  something to run against out of the box; `--regenerate` resynthesizes
  it (optionally with `--noise-deg` for realistic joint-encoder noise).
- `data/real/` -- the actual joint-encoder recordings the manuscript's
  own results were computed from (see "Real-hardware validation" below).
- `generate_table_configs.py` -- an exploratory, secondary generator
  (runs against the nominal model, no injected error, to produce
  whole-body double-support-*checked* candidate postures). Not part of
  the core pipeline -- see "Posture generation" for why.
- `../../tests/test_talos_table_contact.py`,
  `test_talos_table_contact_multichain.py`,
  `test_talos_table_contact_real_data.py`,
  `test_generate_table_configs.py` -- the validation suites (see
  "Verification & validation" / "Real-hardware validation" below).

## Run

```bash
cd examples/talos_table_contact

# Calibrate against the committed noiseless synthetic demo data
python run_calibration.py

# Resynthesize synthetic data with realistic joint-encoder noise
python run_calibration.py --regenerate --noise-deg 0.05 --seed 42

# Calibrate against real hardware data (left, right, and two-chain);
# writes results/{left,right,two_chain}_calibration_report.{yaml,html}
python run_calibration_real_data.py

# Same reports for the synthetic run -> results/synthetic_calibration_report.{yaml,html}
python run_calibration.py

# Skip writing report files, print to stdout only
python run_calibration_real_data.py --no-save-results

# Round-trip / validation test suites (from the figaroh-examples root)
cd ../..
pytest tests/test_talos_table_contact.py -v               # single-chain, synthetic
pytest tests/test_talos_table_contact_multichain.py -v    # two-chain, synthetic
pytest tests/test_talos_table_contact_real_data.py -v     # real hardware data
pytest tests/test_export_report.py -v                     # results-report export
```

### Results report

`run_calibration.py` and `run_calibration_real_data.py` both write a
results report by default: `results/<name>_calibration_report.html` and
a `results/<name>_master_calibration.yaml` deploy-style YAML.
`--output-dir <path>` changes the destination; `--no-save-results` skips
writing files entirely.

**Single chain** (`TalosTableContactCalibration`) uses core FIGAROH's own
standard pipeline, unmodified -- the same one
`examples/tiago/calibration.py` uses:
`calib.solve(method="lm", ...)` -> `calib.export_html_report(...)` ->
`figaroh.tools.geometric_calibration_export.export_geometric_calibration_yaml(calib, ...)`.
This required adapting how the class exposes its measurement, not just
calling `solve()` instead of a bespoke driver:

- `get_pose_from_measure(var)` -- overridden to return the predicted
  plane/contact gap (flat, DOF-major) instead of the base
  implementation's raw `calc_updated_fkm` chain pose, which has no
  meaning for this method.
- `cost_function(var)` -- now builds its residual via core's own
  `_compute_logmap_residuals(self.PEE_measured, self.get_pose_from_measure(var))`
  (a proper SE3 log-map error, geometrically more correct than the
  RPY-component subtraction the earlier version did) plus an L2
  regularization tail, the exact same "position residual +
  regularization, `np.append`'d together" structure
  `examples/tiago/utils/tiago_tools.py`'s own `cost_function` uses.
  `self.PEE_measured` is the constant zero vector -- a flush touch's gap
  target -- so this is a faithful reuse, not a workaround.
- `_compute_validation_metrics()` -- overridden to return `None`. The
  base implementation calls `calc_updated_fkm(..., self.calib_config)`
  directly (bypassing `get_pose_from_measure`) and asserts every name in
  `calib_config["param_name"]` matches a raw joint-offset parameter,
  which fails for this class's `PLANE_TPL`/`CONTACT_TPL` entries (there
  is no joint named `plane_z_s0`). `solve()` calls this unconditionally,
  so it must not raise; returning `None` is that method's own documented
  contract for "no validation available" -- `export_html_report` renders
  it as a plain "no-validation" note. Held-out validation for this
  method is instead done manually in `run_calibration*.py` (swap in a
  different dataset, recompute `gap_metrics`) and printed to the
  terminal alongside the standard report.

One consequence worth knowing, inherited as-is from core (this is not
worked around, to stay faithful to what TIAGo's own calibration does):
when the measurement count barely exceeds the parameter count (the real
left chain's 21 postures &times; 3 measured DOF = 63, almost exactly its
63 total parameters), `calc_stddev`'s degrees-of-freedom denominator
hits zero and every parameter's `std_dev` comes out as `inf` rather than
a fabricated number -- an honest "not enough data to estimate
uncertainty here", not a crash (division by zero on a float just gives
`inf` in Python/NumPy). Also inherited, cosmetic only: the printed
per-DOF table always labels the three measured axes "X/Y/Z (mm)" even
though they're actually (z, roll, pitch) here -- `_compute_per_dof_stats`
takes the first `n` names off a fixed `["X","Y","Z","rx","ry","rz"]`
list rather than indexing by which DOFs are actually marked measured.
The *values* are correct; only that one label is generic.

**Two-chain** (`MultiChainCalibration`) isn't a `BaseCalibration`
subclass at all -- it couples two independent
`TalosTableContactCalibration` instances into one joint solve -- so none
of the above applies, and there is no "standard multi-chain calibration
report" in figaroh to match. `export_report.py` builds a comparable YAML
+ HTML report by hand for this one case, computing the same *kind* of
information (RMSE/MAE, parameter std-dev via the identical
linearized-uncertainty formula `calc_stddev` uses, condition number)
from the coupled solve's own residual.

## Verification & validation

There is no live physical rig to run new experiments on in this
workspace, but there is real recorded data from one (see "Real-hardware
validation" below) -- this section covers the synthetic side: a
**round-trip test with a known ground truth**, which is what makes exact
mechanism correctness checkable (real data alone can't prove the
frame-composition/sign conventions are right, only that the fit
generalizes). Inject
joint-placement errors, a table pose, and a contact-frame offset;
synthesize IK-consistent touches for them (so the true gap is exactly
zero, as with a real successful contact); calibrate a *nominal* model
against those touches; check that the calibrated model's predicted gap
is small both on the training postures and on a **held-out validation
set** the solver never saw. This mirrors exactly how the manuscript
itself validates the method -- residual before/after in mm and degrees,
on both a training and a held-out set -- rather than a "the numbers look
small" claim with nothing to check them against.

**Structural check.** The 15-joint `left_sole_link -> ... ->
gripper_left_base_link` chain (6 leg + 2 torso + 7 arm joints) reduces,
via the same QR-based rank analysis core FIGAROH already ships
(`eliminate_non_dynaffect` / `get_baseParams`), to **57 identifiable
base parameters** -- the count the manuscript reports for this chain. (The
structural fit on the shipped left data keeps 50 Delta X, because core's
absorbed-parameter elimination drops 7 wrist translations on those 21
postures, and the right keeps 57;
both are pinned by `tests/test_talos_table_contact_estimation.py`, see
[the held-out note](../../docs/development/talos-table-contact.md).) `tests/test_talos_table_contact.py::TestChainIdentifiability`
asserts this directly: if this number ever changes, something about the
chain, the measurement mask, or the QR tolerance changed with it.

**Noiseless round trip** (`python run_calibration.py`, default seed):

| | before | after | reduction |
|---|---:|---:|---:|
| train z | 8.28 mm | 0.006 mm | 1440x |
| train roll | 1.19&deg; | 0.0005&deg; | 2475x |
| train pitch | 0.82&deg; | 0.0006&deg; | 1376x |
| held-out z | 9.54 mm | 0.007 mm | 1293x |
| held-out roll | 1.28&deg; | 0.0007&deg; | 1769x |
| held-out pitch | 0.68&deg; | 0.0011&deg; | 613x |

With no measurement noise, the fit drives the gap essentially to the
floating-point noise floor on *both* the training and the held-out set
-- strong evidence the mechanism itself (the joint composition of
`calc_updated_fkm`'s chain pose with the plane- and contact-frame
corrections, and the residual sign/frame conventions) is correct, not
just "small enough to pass".

**With realistic joint-encoder noise** (`--noise-deg 0.05`, a
conservative ~0.05&deg; per-joint reading noise, seed 42):

| | before | after | reduction |
|---|---:|---:|---:|
| train z | 6.45 mm | 0.54 mm | 12x |
| train roll | 0.51&deg; | 0.10&deg; | 5.3x |
| train pitch | 0.52&deg; | 0.10&deg; | 5.0x |
| held-out z | 7.72 mm | 1.45 mm | 5.3x |
| held-out roll | 0.38&deg; | 0.10&deg; | 3.7x |
| held-out pitch | 0.32&deg; | 0.12&deg; | 2.6x |

These are directly comparable in shape (not magnitude -- there's no
sensor/admittance-controller noise in this synthetic rig, so a larger
reduction than the manuscript's real-hardware 2.3-3x is expected) to
the manuscript's own reported numbers: pre-calibration errors of a
similar order (mm-scale height, sub-degree-to-degree-scale tilt),
reduced by roughly an order of magnitude on training data and somewhat
less on held-out data -- the same qualitative pattern a real, working
calibration should show.

**What the test does *not* assert: exact recovery of the injected plane
and contact-frame values.** A table-height error and certain leg/torso
length errors both shift the observed contact height by the same
amount; a single-plane, single-chain measurement cannot tell them apart
(this is physics, not a bug -- see the manuscript's own identifiability
discussion). The recovered `plane_z`/`contact_z` estimates land in the
same few-millimeter regime as the injected ground truth but are not
expected to match it digit-for-digit; `TestPlaneAndContactRecoveryOrderOfMagnitude`
checks only that they stay physically plausible, not that they're exact.
What *does* have to match, and is asserted directly, is the held-out
gap: if the calibration is wrong, it stops predicting new touches
correctly, whatever the individual parameter values happen to be.

## Real-hardware validation

Everything above is synthetic. This section is not: `data/real/` holds
the actual joint-encoder recordings from the physical rig, copied from
the deprecated FIGAROH repository's `data/talos/contacts/`:

| file | source | postures |
|---|---|---:|
| `left_train.csv` | `compiled_measurements_left_1028.csv` (2022-10-28) | 21 |
| `right_train.csv` | `compiled_measurements_right_1107.csv` (2022-11-07) | 29 |
| `left_validation.csv` | `validation_left_1107.csv` (2022-11-07) | 9 |
| `right_validation.csv` | `validation_right_1107.csv` (2022-11-07) | 9 |

These are the exact files the deprecated prototype script
(`scripts/talos_contact_calibration.py`) used, and the manuscript's own
2.3x cross-validated pose-error reduction was computed from. There is no
ground truth to recover here -- this is real, already-uncalibrated
hardware -- so "verification" means what it means for the manuscript
itself: does the gap actually drop, on training postures *and* on a
genuinely disjoint held-out set recorded on a different day, when this
implementation's own faithful cost function (not the prototype's cruder
session-mean-centering trick) is fit to it.

**Two real bugs, found and fixed while wiring this up:**

1. *Column-alignment.* 3 of the 4 CSVs have a header missing its leading
   placeholder columns, which silently shifts every column by 4 if read
   with `pandas.read_csv`'s own header -- putting metadata strings like
   `"talos/left_gripper"` where a joint angle should be.
   `run_calibration_real_data.py` parses the raw row layout directly
   instead of trusting the header (see its docstring), and
   `test_joint_values_are_within_talos_limits` guards against this
   regressing silently again.
2. *Sample-starved identifiability.* `create_param_list()`'s QR-based
   rank-revealing check (`calculate_base_kinematics_regressor`) samples
   `calib_config["NbSample"]` *random* configurations internally to test
   which raw parameters are structurally identifiable -- it never reads
   the real training data at all for this step. Since `NbSample` was
   being read from however many real postures happened to be loaded, the
   left chain's only 21 training postures meant only 21 random probes,
   which under-detected weakly-identifiable directions: **50/90** raw
   parameters found identifiable, instead of the chain's true rank of
   57 (confirmed by forcing more probes with the same chain). Fixed in
   `TalosTableContactCalibration.initialize()`: the identifiability
   check now always runs with at least
   `MIN_IDENTIFIABILITY_SAMPLES = 65` random probes, decoupled from how
   much real data is actually available for the fit itself. The rank
   analysis now reports 57 for the chain; the shipped left fit keeps 50
   Delta X, the right 57.

**Results** (`python run_calibration_real_data.py`). The nominal table
pose and contact offset are rough guesses (the table is about 0.29 m from
the real one), so the real-data chains start from the table-only fit on
their own training file (plane z/roll/pitch, no Delta X, no ridge,
`contact_z` fixed at nominal); `_build_chain(anchor=False)` keeps the old
start. The table below is the `structural` + `ordered` fit, validation RMS
under the training table (the *transfer* metric), with the table-only fit
as the baseline. Full tables for every estimation method, the
re-registered metric and the simulation study are in
[`docs/development/talos-table-contact.md`](../../docs/development/talos-table-contact.md).

| single chain | Training z | Held-out z (table-only &rarr; structural) | Held-out roll | Held-out pitch |
|---|---:|---:|---:|---:|
| Left | 0.60 mm | 8.38 &rarr; 7.73 mm | 0.73&deg; | 0.52&deg; |
| Right | 1.23 mm | 18.23 &rarr; 7.58 mm | 1.00&deg; | 0.58&deg; |

Anchoring moved the earlier frozen held-out z (left 7.55 &rarr; 7.73 mm,
right 7.69 &rarr; 7.58 mm; two-chain left 5.098 &rarr; 5.154 mm, right
8.394 &rarr; 8.774 mm). On the left chain the structural fit is barely
better than the five-parameter table-only baseline; the `map` and `map_cv`
methods (left 4.81 / 4.60 mm) are better, on the right chain they are not.

Fitting both chains jointly via `MultiChainCalibration` shares 4 torso
axes (`d_phix_torso_2_joint`, `d_phiy_torso_2_joint`,
`d_px_torso_2_joint`, `d_py_torso_2_joint` -- union 103 identifiable
params vs. the naive sum of 107; a structural diagnostic only):

| two-chain, shared torso | Training z | Held-out z | Held-out roll | Held-out pitch |
|---|---:|---:|---:|---:|
| Left | 1.41 mm | 5.15 mm | 0.46&deg; | 0.49&deg; |
| Right | 1.31 mm | 8.77 mm | 1.00&deg; | 0.58&deg; |

**Reproducibility.** The identifiable parameter set is chosen from random
configurations. Among exactly dependent torso columns, LAPACK's pivoted QR
picks a different subset for each draw, and the two-chain fit shares the
intersection of the two chains' subsets, so with the default selection the
shared axes (2 to 5) and the left held-out z (4.9–6.4 mm over
`random_seed` 0–4) changed with the draw
([figaroh-plus#204](https://github.com/thanhndv212/figaroh-plus/issues/204)).
Both table configs therefore set `estimation.structural_selection: ordered`,
which keeps the first independent columns in model order (proximal joint
first). The tables above are identical for every `random_seed`. The order is
a convention, not something the data decides: other orders give other,
equally reproducible, numbers. Also, core's printed "CALIBRATION
QUALITY REPORT" labels the three residual rows X/Y/Z in mm; here they are
contact height (mm), roll and pitch, so use the `Training-set gap` /
`Held-out validation gap` blocks instead
([figaroh-plus#100](https://github.com/thanhndv212/figaroh-plus/issues/100)).
Full observation semantics and baseline:
[`docs/development/talos-contact-calibration-audit-2026-10-04.md`](../../docs/development/talos-contact-calibration-audit-2026-10-04.md).

As in the synthetic two-chain test, sharing helps the data-poorer left
chain on held-out postures (7.73 mm alone vs. 5.15 mm shared). The right
chain, with more of its own training data, gets worse (7.58 mm
alone vs. 8.77 mm shared): the two datasets were recorded 11 days apart,
possibly under not quite identical mechanical conditions, and the shared
torso axes trade the right chain's fit for the left's.

### Detailed comparison against the manuscript's own numbers

The manuscript reports (real hardware, one representative chain):

| | Manuscript training (31 postures) | Manuscript held-out (9 postures) |
|---|---:|---:|
| z | 9.19 &rarr; 2.88 mm (3.2x) | 9.89 &rarr; 4.54 mm (2.2x) |
| roll | 1.12&deg; &rarr; 0.31&deg; (3.6x) | 1.18&deg; &rarr; 0.56&deg; (2.1x) |
| pitch | 1.02&deg; &rarr; 0.33&deg; (3.1x) | 0.98&deg; &rarr; 0.34&deg; (2.9x) |

Reading this against the tables above:

- **Structural match.** The rank analysis finds 57 base
  parameters, matching the manuscript's own count for this 15-joint
  chain -- once the sample-starved-identifiability bug above was fixed.
  This is the single most important number in the comparison: it means
  the chain definition, the DOF mask, and the QR reduction are all
  faithful to the manuscript, independent of any tuning.
- **Pre-calibration ("before") numbers are not comparable, and that's
  expected, not a discrepancy.** The manuscript's own before-gap
  (~9-10mm) implies they started from a nominal table pose that was
  already reasonably well characterized (measured or CAD-derived) for
  their specific rig. This port's nominal table pose/contact offset are
  arbitrary placeholders (borrowed from the synthetic demo, since this
  specific physical rig's exact geometry was never independently
  surveyed here) -- hence a gap of roughly 0.29 m before calibration (the pre-anchoring
  runs started from 280-290 mm; that start is no longer the reported one). `PLANE_TPL` is
  designed to absorb exactly this kind of large, unknown nominal error,
  and the after-calibration numbers show it does.
- **Post-calibration (held-out) numbers *are* comparable, and they
  land in the same regime.** 7.58-7.73mm here vs. 4.54mm in the
  manuscript; roll 0.73-1.00&deg; here vs. 0.56&deg; in the manuscript, pitch
  0.52-0.58&deg; vs. 0.34&deg;.
  Same order of magnitude, both chains about equally far from the
  manuscript's number. Given the manuscript's rig had an accurately-known
  nominal table pose and this one doesn't, landing within roughly 2x of
  their held-out residual on real data neither of us tuned for is a
  meaningful result, not a coincidence.
- **Posture counts differ.** Manuscript: 31 training / 9 held-out per
  chain. Here: 21 (left) / 29 (right) training, 9 / 9 held-out. The
  held-out counts match exactly; the training counts don't, and it's not
  known from the data alone whether the manuscript's "31" refers to a
  different chain, a combined count, or a superset of what ended up in
  these specific compiled CSVs -- flagged rather than silently assumed
  to line up.
- **The recovered `plane_z` is not the table height.** `contact_z` is
  collinear with `plane_z` (a table-height error and a contact-offset
  error shift the observed gap identically), so it is fixed at nominal and
  `plane_z` absorbs its error. This does not affect the held-out prediction
  quality, which is what is compared above.

`tests/test_talos_table_contact_real_data.py` (11 tests) asserts:
training-gap reduction, held-out generalization, held-out residual
magnitude in the manuscript's ballpark, the shared-torso structural
properties, and the column-alignment regression guard above.

## Two-chain coupling

`MultiChainCalibration` fits the left chain (`left_sole_link ->
gripper_left_base_link`) and the right chain (`right_sole_link ->
gripper_right_base_link`) *jointly*, so a joint-placement correction both
chains can identify -- physically, this means a torso joint, the only
joint set on the kinematic path of both -- is fit as one shared value
instead of two independent (and generally inconsistent) per-chain
estimates of what is really the same physical offset.

This is sound, not just convenient, because of how
`calc_updated_fkm` (core FIGAROH, unmodified) consumes parameter names:
each chain's own QR-based base-parameter reduction reports a
well-conditioned *subset* of the raw, single-`(joint, axis)`
`d_px_<joint>`/... names -- never a combined linear-combination under a
new name -- and `calc_updated_fkm` looks each one up by a literal
substring match against the joint's own name. A raw name's meaning ("the
correction to this joint's own placement") therefore doesn't depend on
which chain is evaluating it, so if the *same* name is independently
found identifiable by both chains, treating it as one shared scalar fed
into both chains' forward kinematics is exactly the coupling a real
two-armed calibration needs -- see `MultiChainCalibration`'s docstring
for the full argument.

`tests/test_talos_table_contact_multichain.py` validates this the same
way as the single-chain suite (inject a *known* ground truth -- one
shared torso error, one physical table, independent per-side leg/arm
errors and gripper offsets -- synthesize touches for both chains,
calibrate jointly, check training + held-out gap reduction on both), plus
two structural checks specific to the coupling itself:

- the union of both chains' identifiable Delta-X parameters is strictly
  smaller than the naive sum `left.n_deltaX + right.n_deltaX` -- proof
  that sharing actually happened, not just that the code ran;
- every shared parameter name references a torso joint -- the only
  physically-shared joint set, so anything else showing up there would
  indicate a bug, not a feature.

## Posture generation

**Status: exploratory, not part of the core pipeline.** In the real
execution stack, choosing which postures to attempt is
[HPP](https://github.com/agimus/agimus-demos/tree/master/talos/calibration/contact)'s
job -- a Gauss-Newton solve over the *actual* whole-body equilibrium and
contact constraints together (the manuscript's Algorithm 1), not
something worth re-deriving from a bare kinematic IK in FIGAROH. What
follows is a best-effort, self-contained approximation built anyway (real
double-support balance and joint-limit checks, not just random sampling),
kept because it's genuinely tested and honestly limited rather than
discarded, but it should not be read as a substitute for HPP's role, and
no further effort is planned here. Calibrating against real data (above)
did not depend on it in any way -- that data came from postures HPP (or
its predecessor) already picked.

`generate_table_configs.py` produces candidate whole-body postures for an
*actual* data-collection session -- a different job from
`generate_synthetic_data.py`'s (which injects a fake ground truth purely
to make the calibration round-trip testable). Given a random touch target
on the table, it:

1. solves the flush-contact IK for the left chain (as in
   `generate_synthetic_data.py`);
2. re-solves the right leg back to a flat, neutral double-support stance
   *given that posture's torso lean* -- closing the loop on only
   `(z, roll, pitch)`, the same "3 informative DOF" convention the
   table-contact measurement model itself uses (a standing robot isn't
   required to plant its foot at one exact `(x, y, yaw)`, only flat; the
   full 6-DOF pose over-constrains the redundant, limited-range leg and
   fails to converge for postures that are perfectly fine physically);
3. rejects the candidate if any active joint (21 total: the 15-joint left
   chain plus the 6-joint right leg) sits within a limit margin, or if
   the resulting whole-body center of mass falls outside the convex hull
   of both feet's footprints (a real, if approximate, double-support
   quasi-static equilibrium check, via `pin.centerOfMass` and a
   `scipy.spatial.Delaunay` point-in-hull test).

`tests/test_generate_table_configs.py` independently re-verifies every
physical claim an accepted posture makes -- flush contact, flat right
foot, CoM in the support polygon, no joint past its limit -- by
recomputing them from scratch off the recorded joint angles, rather than
trusting the generator's own bookkeeping.

**Expect a low acceptance rate** (low single-digit percent at the
defaults) -- this IK has no whole-body posture-comfort prior (unlike a
real task-priority controller), so a fair number of otherwise-valid
touches end up needing some joint at its limit once the right leg also
has to re-plant. This is an honest property of a bare kinematic
generator, not a bug; budget `--n-candidates` in the hundreds to a few
thousand, or narrow the sampling range for a higher yield.

Its CSV output uses the same joint-angle-column schema as
`generate_synthetic_data.py`'s, so it can be fed directly as
`TalosTableContactCalibration`'s `data_file` -- or, via
`figaroh.calibration.calibration_tools.load_data`, into
`BaseOptimalCalibration.load_candidate_configurations()`'s CSV path,
letting core FIGAROH's SOCP + **IROC** optimal-configuration selection
(`calculate_optimal_configurations(selection_method="iroc")`, added to
`figaroh.optimal.base_optimal_calibration` alongside this example -- rank
candidates by SOCP weight, then grow the selected subset until the
normalized D-optimality criterion plateaus, an automatic minimal-count
selection instead of a fixed weight threshold) pick the minimal
informative subset of these physically-valid candidates to actually
execute on the robot.

**Not checked: mesh-level self-collision.** TALOS's URDF in this repo
ships no SRDF collision-pairs/exclusion list, and naively calling
`collision_model.addAllCollisionPairs()` without one flags every
anatomically-adjacent, permanently-touching link pair as a "collision" --
false positives, not a real check. Left as future work.

## What the config does not cover

The config uses the unified (`extends:` + `tasks.*`) format like the other
examples in this repo. That format's `measurements.markers[]` schema has no concept of an
independently-estimated plane frame (it assumes every marker's target
is either externally measured or a known/unknown *tool* frame via
`EE_TPL`) -- there's nowhere to declare `PLANE_TPL` from YAML yet. Rather
than force-fit this method's parametrization into a schema that doesn't
support it (or extend core FIGAROH's config parser for a single,
unproven example), this class builds `PLANE_TPL`/`CONTACT_TPL` in Python
(`TalosTableContactCalibration.initialize()`) on top of a plain
YAML for everything the standard schema *does* already cover (chain
frames, the DOF mask, sample count). If this pattern proves useful for a
second robot, promoting the plane-frame concept into `calc_updated_fkm`
itself (a third named frame type alongside `BASE_TPL`/`EE_TPL`) is the
natural next step -- see the engineering report's Option B.

## What's not here

The admittance controller (force-normal-to-plane, zero-wrist-moment
regulation, force/torque-based contact detection and release), and the
HPP whole-body-equilibrium-and-contact-constraint path planning /
execution that a *real* run of this method needs on the physical robot
are **not FIGAROH's job** and are not implemented here. They live in a
separate ROS/HPP/Stack-of-Tasks stack:
[`agimus-demos/talos/calibration/contact`](https://github.com/agimus/agimus-demos/tree/master/talos/calibration/contact).
This example assumes that stack (or an equivalent) has already produced
a CSV of joint angles per successful contact -- the same assumption the
other CSV-driven examples in this repo make about their own data.
`generate_table_configs.py` (above) covers the *offline candidate
selection* half of posture generation (which configurations are worth
attempting, kinematically and w.r.t. balance) but not mesh-level
self-collision, nor the real-time execution/planning itself.

## Notes

- Chains: `left_sole_link -> gripper_left_base_link` and
  `right_sole_link -> gripper_right_base_link` (each leg + torso + arm --
  15 joints), matching the manuscript's chain definitions, solved jointly
  via `MultiChainCalibration` (see "Two-chain coupling" above) so the
  shared torso parameters get constrained by both feet at once -- the
  full "whole-body" claim.
- The nominal table pose and contact-frame offset
  (`generate_synthetic_data.NOMINAL_TABLE_POSE` /
  `NOMINAL_CONTACT_OFFSET`) were picked by probing TALOS's own reachable
  workspace and the real `gripper_left_base_link -> fingertip` offset
  from the URDF, not invented arbitrarily -- see the docstrings for how.

### Scope of saved-file checks

The single-chain PAL YAML carries robot joint corrections. The fitted
table planes and contact frames remain part of the measurement setup.
The marker-pose verifier in FIGAROH 1.3.1 cannot evaluate the resulting
contact gaps. Synthetic and real single-chain exports therefore print
`NOT_EVALUATED` and record `export: not_run` in the archived stages.
Training and held-out gap measurements remain separate. The two-chain
YAML is a calibration report, not a deployable PAL model.

[Core issue #292](https://github.com/thanhndv212/figaroh-plus/issues/292)
tracks verification of the signed gap after reloading the robot model.
