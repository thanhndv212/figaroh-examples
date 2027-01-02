# TIAGo Robot Calibration and Identification Framework

This repository provides a comprehensive framework for calibrating and identifying the kinematic and dynamic parameters of the TIAGo mobile manipulator robot. The framework addresses the fundamental challenge of achieving high-precision robot modeling through systematic experimental design and parameter estimation.

## Overview

The TIAGo mobile manipulator requires accurate modeling for precision tasks such as manipulation, navigation, and human-robot interaction. This framework provides four interconnected tools that systematically improve robot accuracy:

1. **Kinematic Calibration** - Correct geometric errors in robot structure
2. **Dynamic Parameter Identification** - Identify physical properties for accurate dynamics
3. **Optimal Configuration Generation** - Scientifically select measurement poses
4. **Optimal Trajectory Generation** - Create information-rich motion for identification

## Tasks and Methodology

### 1. Kinematic Calibration Task (`calibration.py`)

**Reference workflow.** One headless command fits, reports every frozen
held-out session, exports and reloads the URDF and PAL file, and archives
the run:

```bash
python reference_run.py --asset-id <unit>
```

What it writes, the reference result and its limitations:
[calibration reference workflow](../../docs/development/tiago-calibration-reference.md).

Dynamic identification (`identification_reference.py`: `physical-fit` and
`reject` cases, exported and reloaded URDF, held-out report):
[identification reference workflow](../../docs/development/identification-reference-workflow.md).
Log-Cholesky against OLS and OLS+SDP on the same recorded sessions
(`log_cholesky_benchmark.py`, core `devel` ≥ 21994ed):
[LC1 on TIAGo](../../docs/development/tiago-log-cholesky-lc1.md).
`calibration.py` below is the interactive tool (plots, 3D viewer, saved
results, separate export).

#### Problem Statement
Manufacturing tolerances, assembly errors, and component wear introduce systematic errors in robot kinematics. These errors can cause position inaccuracies of several millimeters to centimeters, making precision tasks impossible.

#### What This Task Solves
- **Joint offset errors**: Incorrect zero positions of robot joints
- **Link length errors**: Variations from nominal link dimensions
- **Link orientation errors**: Misaligned coordinate frames between links
- **Camera-robot calibration**: Unknown transformation between external sensors and robot base
- **End-effector calibration**: Tool center point and orientation uncertainties

#### Methodology
The calibration process uses external position measurements (from cameras, laser trackers, or coordinate measuring machines) to identify kinematic parameter errors:

1. **Data Collection**: Move robot to various configurations and measure end-effector positions
2. **Parameter Estimation**: Use nonlinear least squares to minimize difference between measured and predicted positions
3. **Error Modeling**: Model systematic errors as deviations from nominal kinematic parameters
4. **Validation**: Verify improved accuracy across robot workspace

**Which parameters are estimated** is a choice (`parameters.estimation` in
`config/tiago_unified_config.yaml`): the default `structural`, or
`excitation`, `map`, `map_cv`, `cv_subset`. See figaroh-plus's
[guide](https://github.com/thanhndv212/figaroh-plus/blob/devel/docs/source/tutorials/calibration_estimation_guide.md).
TIAGo evidence for the choice:
[held-out protocol](../../docs/development/tiago-mocap-heldout-protocol.md)
(real mocap sessions) and
[synthetic truth fixture](../../docs/development/tiago-calibration-synthetic-truth.md)
(`calibration_truth.py --methods` compares the methods against a known truth).

**Outputs.** The calibration writes three things:
- a modified URDF;
- a PAL `master_calibration.yaml` with the same joint corrections;
- the metrology frames (base frame and marker point), which belong to the
  mocap setup and go in neither file.

[Exported URDF and PAL file](../../docs/development/tiago-calibration-export.md)
(`export_check.py`) shows that both outputs reproduce the calibrated model
on all four sessions. It also explains which corrections are identified and
which are redistributed.

With [core #287](https://github.com/thanhndv212/figaroh-plus/pull/287),
`calibration.py` compares the saved URDF and full PAL YAML with the solved
marker poses on the training postures before writing the verdict and archive.
The console separately reports measured residuals and the size of the
corrections relative to the nominal URDF. A failed export check exits 1.
Use `--no-geometric-calibration-yaml` for URDF-only verification.
`--calibrate-only` skips both exports. A later `--update-model` can compare
against nominal FK but reports export fidelity as `NOT_EVALUATED` because
the saved NPZ lacks the solved model. Core 1.3.0 also reports full-pose
verification as unavailable.

**Head camera instead of mocap** ([#101](https://github.com/thanhndv212/figaroh-examples/issues/101)).
`head_camera_study.py` fits the arm joint offsets from the head camera's
chessboard poses and compares them with the motion capture on the same
postures (2023-10-27), against bands written beforehand. Result: the camera is
not consistent with mocap for arm calibration. Results and caveats are in the
[note](../../docs/development/tiago-head-camera.md). Run it with
`python head_camera_study.py --archive --no-plot` (about 10 s).

**Mathematical Foundation**:
```
P_measured = forward_kinematics(q, θ_nominal + Δθ) + ε
```
Where:
- `P_measured`: Measured end-effector position
- `q`: Joint angles
- `θ_nominal`: Nominal kinematic parameters
- `Δθ`: Parameter corrections (what we solve for)
- `ε`: Measurement noise

#### Expected Results
On the shipped mocap data (`joint_offset`, marker 1, reference workflow):
2.88 mm on the training session and 3.8–4.2 mm RMSE on the three held-out
sessions, against 419 mm for the nominal model before the mocap frame is
estimated. Postures outside the training range reach about 6.5 mm.

---

### 2. Dynamic Parameter Identification Task (`identification.py`)

#### Problem Statement
Accurate dynamic models are essential for:
- High-performance motion control with feedforward compensation
- Energy-efficient trajectory planning
- Collision detection and safety monitoring
- Digital twin applications and simulation

Default robot models from CAD often have 20-50% errors in dynamic parameters.

#### What This Task Solves
- **Mass parameters**: True masses of robot links including motors, sensors, cables
- **Inertia tensors**: Complete 3x3 inertia matrices for each link
- **Center of mass locations**: Actual mass distribution within each link
- **Friction identification**: Viscous and Coulomb friction in joints and gearboxes
- **Motor parameters**: Torque constants, gear ratios, and transmission properties

#### Methodology
Dynamic identification uses the fundamental robot dynamics equation:
```
τ = M(q)q̈ + C(q,q̇)q̇ + G(q) + F(q̇)
```

This is rewritten in linear form as:
```
τ = W(q, q̇, q̈) × φ
```
Where:
- `τ`: Joint torques (measured)
- `W`: Regressor matrix (computed from motion)
- `φ`: Dynamic parameters (unknown, to be identified)

**Process Steps**:
1. **Exciting Trajectory Execution**: Run robot through motions that activate all dynamic effects
2. **Data Acquisition**: Record joint positions, velocities, accelerations, and torques
3. **Signal Processing**: Filter sensor noise and estimate accelerations
4. **Regressor Construction**: Build observation matrix relating motion to parameters
5. **Base Parameter Calculation**: Identify minimal set of observable parameters
6. **Parameter Estimation**: Solve linear least squares problem
7. **Model Validation**: Compare predicted vs. measured torques

#### Technical Features
- **Signal Filtering**: Median filters remove outliers, Butterworth filters remove noise
- **Base Parameters**: QR decomposition identifies minimal identifiable parameter set
- **Motor Modeling**: Accounts for gear ratios, motor constants, gravity effects
- **Data Decimation**: Reduces computational load while preserving information

#### Expected Results
- Dynamic parameter identification with <5% uncertainty
- Torque prediction accuracy >95%
- Validated dynamic model for control applications
- Reduced tracking errors in high-speed motions

---

### 3. Optimal Configuration Generation Task (`optimal_config.py`)

#### Problem Statement
Traditional calibration uses ad-hoc robot configurations (grid patterns, random poses, manual selection). This approach:
- Requires many measurements (100-500 poses)
- May miss critical parameter dependencies
- Provides poor parameter observability
- Wastes experimental time and effort

#### What This Task Solves
**Optimal Experimental Design**: Mathematically determine the minimum number of robot configurations that provide maximum information about kinematic parameters.

#### Scientific Approach
Uses **D-optimal design** theory to select configurations that maximize the determinant of the Fisher Information Matrix:

```
maximize: det(R^T R)^(1/n)
subject to: feasibility constraints
```

Where:
- `R`: Regressor matrix relating configurations to parameters
- `det()^(1/n)`: Generalized condition number
- Higher determinant = better parameter observability

#### Methodology
1. **Candidate Generation**: Create large set of feasible robot configurations (1000-10000 poses)
2. **Observability Analysis**: For each configuration, compute contribution to parameter observability
3. **Information Matrix Construction**: Build matrix quantifying parameter correlations
4. **Optimization**: Use Second-Order Cone Programming (SOCP) to select optimal subset
5. **Configuration Selection**: Choose configurations with highest information weights
6. **Validation**: Verify selected poses provide sufficient parameter excitation

#### Mathematical Formulation
The optimization problem is formulated as:
- **Variables**: Weight w[i] for each candidate configuration i
- **Objective**: Maximize weighted determinant of information matrix
- **Constraints**:
  - Sum of weights ≤ 1 (convex combination)
  - Non-negativity of weights
  - Configuration feasibility

#### Expected Results
- 70-80% reduction in required measurements (from 100+ to 20-30 poses)
- Guaranteed parameter observability
- Optimal information content per measurement
- Scientific basis for experimental design
- Automated configuration selection process

---

### 4. Optimal Trajectory Generation Task (`optimal_trajectory.py`)

#### Problem Statement
Dynamic parameter identification requires "exciting" trajectories that:
- Activate all robot dynamics (inertial, Coriolis, gravitational effects)
- Provide good numerical conditioning for parameter estimation
- Respect all robot constraints (joint limits, collision avoidance, actuator limits)
- Minimize identification uncertainty

Manual trajectory design is difficult and often suboptimal.

#### What This Task Solves
**Optimal Exciting Trajectory Design**: Automatically generate robot motions that maximize dynamic parameter observability while satisfying all physical constraints.

#### Technical Approach
The task formulates trajectory optimization as a constrained nonlinear programming problem:

```
minimize: condition_number(W_base(trajectory))
subject to:
- Joint position, velocity, acceleration limits
- Joint torque/force limits
- Self-collision avoidance
- Trajectory smoothness (C² continuity)
```

#### Methodology
1. **Trajectory Parameterization**: Use cubic splines with optimized waypoints for smooth, differentiable motion
2. **Dynamic Regressor Construction**: Build observation matrix relating trajectory to dynamic parameters
3. **Base Parameter Analysis**: Identify minimal set of observable dynamic parameters
4. **Constraint Formulation**: Include all robot physical limitations
5. **Sequential Optimization**: Generate multiple trajectory segments and stack for rich excitation
6. **Collision Modeling**: Use simplified geometric models for real-time constraint evaluation
7. **Numerical Optimization**: Employ IPOPT (Interior Point Optimizer) for robust solution

#### Trajectory Features
- **Smoothness**: C² continuous trajectories safe for robot execution
- **Excitation**: Motions that activate all dynamic coupling effects
- **Feasibility**: Guaranteed constraint satisfaction
- **Optimality**: Minimized condition number for best parameter estimation
- **Modularity**: Stackable trajectory segments for long experiments

#### Constraint Handling
1. **Kinematic Constraints**:
   - Joint position limits: q_min ≤ q(t) ≤ q_max
   - Velocity limits: |q̇(t)| ≤ q̇_max
   - Acceleration limits: |q̈(t)| ≤ q̈_max

2. **Dynamic Constraints**:
   - Torque limits: |τ(t)| ≤ τ_max
   - Power limitations: |τ(t) × q̇(t)| ≤ P_max

3. **Geometric Constraints**:
   - Self-collision avoidance: d(link_i, link_j) ≥ d_safe
   - Workspace boundaries: robot stays within allowed regions

4. **Trajectory Constraints**:
   - Smooth connections between segments
   - Specified start/end conditions

#### Expected Results
- Optimal condition number for dynamic parameter identification
- 10-100x improvement in regressor conditioning compared to ad-hoc trajectories
- Guaranteed constraint satisfaction during execution
- Automated trajectory design eliminating manual tuning
- Validated exciting motions for any robot configuration

---

### 5. Wrist Force/Torque Sensor (`wrist_load.py`)

Finds what is mounted on the wrist sensor and the bias of the sensor, from real
recordings in free motion, with core's `identify_sensor_load()` (experimental).
Then `compensate_wrench()` removes both from two other sessions:

```bash
cd examples/tiago
python wrist_load.py
```

| Recording | Mass beyond the sensor |
|---|---|
| `calibration_slow` | 0.793 kg |
| `dynamic`, same hand | 0.795 kg |
| `calibration_weight`, with a payload | 1.267 kg |

Without contact, about 0.4 N RMS or less remains per force axis. The payload is
0.473 kg from the difference of the loads, and 0.498 kg from the force that
remains: the bias moved by about 0.3 N between the sessions. Nobody weighed the
hand or the payload, so this shows agreement, not accuracy.

---

### 6. Experimental: Suspension Identification & Empirical Backlash Compensation

> **Status: research/experimental.** These two scripts are standalone —
> neither subclasses nor modifies `BaseIdentification` — and are not part
> of the core calibration/identification workflow above. See the
> [TIAGo suspension/backlash decision record](https://github.com/thanhndv212/figaroh-plus/blob/main/docs/decisions/tiago-suspension-backlash-examples.md)
> in the main FIGAROH repository for the full design rationale and
> promotion criteria before relying on either for anything beyond
> exploratory research.

#### `suspension_identification.py` — generalized-base suspension

Identifies TIAGo's mobile base as one 12-parameter generalized 6-DOF
spring-damper (`[kx,cx,ky,cy,kz,cz,krx,crx,kry,cry,krz,crz]`) from a
fixed marker-to-base transform, using Vicon base-marker motion and
force-plate wrench measurements. Weighted linear least squares with
rank/condition-number diagnostics (`fit_generalized_base_suspension`);
rejects rank-deficient excitation rather than returning an unreliable fit.

```bash
cd examples/tiago
python suspension_identification.py --data synthetic   # exact recovery, sanity check
python suspension_identification.py --data real         # bundled historical Vicon/force-plate log
```

#### `backlash_empirical_surface.py` — empirical backlash-compensation surface

Ports the historical `figaroh-plus` `SurfaceFitting` prototype: a
direction-gated polynomial surface (`EmpiricalBacklashSurface`) predicting
the relative-minus-absolute encoder difference from joint position and
Pinocchio generalized gravity torque, blended by a logistic gate on
velocity direction. Fit as an equivalent weighted linear least-squares
problem instead of the original's nonlinear `scipy.optimize.least_squares`
(the coefficients are linear once the gate steepness is fixed).

```bash
cd examples/tiago
python backlash_empirical_surface.py --data synthetic
python backlash_empirical_surface.py --data real --joint arm_6_joint
python backlash_empirical_surface.py --data real --joint all   # sweep all 7 arm
                                                                  # joints + full
                                                                  # HTML report
```

`--joint all` fits every arm joint (with automatic per-joint polynomial-
degree backoff and structurally-zero design-matrix column removal for
joints whose rotation axis doesn't couple to gravity) and writes a
self-contained HTML report — statistics table, fit-quality comparison
chart, and per-joint interactive 3D regression plots — to
`results/backlash/real_all_joints_report.html`, alongside the JSON report.

#### `backlash_study.py` — backlash surface study (#71)

Fits the structural-error plus backlash model on the 2023-07-24 run, scores it
against the baselines B0 (offset), B1 (direction constant) and B2 (the
empirical surface above) on the 2023-03-09 run, applies the verdict rules V1 to
V3 with the flags N1 to N6, and runs descriptive prediction checks on the
joint-inspection bags. The verdicts are labelled validation-level. Results and
caveats: `docs/development/tiago-backlash.md`, part 2.

```bash
MPLBACKEND=Agg python backlash_study.py --no-plot
MPLBACKEND=Agg python backlash_study.py --archive --no-plot   # run archive
```

Both examples' fixture datasets are copied verbatim from the reachable
`figaroh-plus` ref at commit `2218d77638e0148afd3b358fa51702f8b82f4100`;
see `data/README.md` for provenance and known caveats.

---

## Installation and Dependencies

### Required Packages
```bash
# Core dependencies
pip install numpy scipy matplotlib picos cvxopt
pip install pandas numdifftools cyipopt

# Robotics libraries
pip install pinocchio
```

### FIGAROH Framework
This implementation requires the FIGAROH library:
```bash
cd figaroh/
pip install -e .
```

## Usage Workflow

### Complete Calibration Pipeline

1. **Generate Optimal Calibration Configurations**:
   ```bash
   python optimal_config.py -e hey5
   ```
   Output: `tiago_optimal_configurations_hey5.yaml`

2. **Collect Calibration Data**:
   - Move robot to optimal configurations
   - Measure end-effector positions with external sensors
   - Save measurement data

3. **Perform Kinematic Calibration**:
   ```bash
   # Full pipeline: calibrate → plot → save → export → viser viz
   python calibration.py

   # Or calibrate only, then update model separately
   python calibration.py --calibrate-only
   python calibration.py --update-model
   ```
   Output: Timestamped `.npz` results and modified URDF

4. **Generate Optimal Identification Trajectory**:
   ```bash
   python optimal_trajectory.py
   ```
   Output: Optimal exciting trajectory

5. **Execute Trajectory and Collect Data**:
   - Run robot through optimal trajectory
   - Record joint positions, velocities, torques
   - Save dynamic data

6. **Perform Dynamic Identification**:
   ```bash
   python identification.py
   ```
   Output: Identified dynamic parameters

### Configuration Files

All scripts default to using the unified configuration:
- `config/tiago_unified_config.yaml` (**default**): Main unified config with template inheritance
- `config/tiago_unified_config_hey5.yaml`: Unified config for TIAGo with Hey5 hand (eye-hand calibration, used by `optimal_config.py`)

Legacy and broken configs have been moved to `config/archive/`. See `config/README.md` for details.

Override the default config with `--config <path>` on any script.

### Usage

```bash
# ── Kinematic calibration ────────────────────────────────────────
# Full pipeline: calibrate → plot → save → export → viser viz
python calibration.py

# Calibrate only (save timestamped .npz, skip export)
python calibration.py --calibrate-only

# Load saved results → export URDF → verify FK (interactive .npz selection)
python calibration.py --update-model

# Visually validate a previously exported modified URDF
python calibration.py --viz-validation
python calibration.py --viz-validation --model urdf/tiago_48_schunk_modified_20260127.urdf

# Interactive step selection
python calibration.py --interactive

# Suppress plots (useful in CI/headless)
python calibration.py --no-plot

# Show all flags
python calibration.py --help

# Equivalent to calibration.py --update-model
python update_model.py

# ── Dynamic parameter identification ────────────────────────────
python identification.py

# Skip the HTML report / verification verdict (both on by default)
python identification.py --no-html-report --no-verify

# ── Optimal configuration generation ─────────────────────────────
python optimal_config.py --end-effector hey5

# ── Optimal trajectory generation (requires IPOPT) ───────────────
python optimal_trajectory.py
```

All saved files are timestamped to avoid overwriting:
- Calibration results: `data/calibration/calibration_results_{ts}.npz`
- Modified URDFs: `urdf/tiago_48_schunk_modified_{ts}.urdf`

### Quality reports & verification

`calibration.py` and `identification.py` (`--html-report`/`--verify`, both
on by default) write a self-contained HTML diagnostic report and a
machine-readable pass/fail verdict to the run directory
(`results/runs/tiago-<asset>/{calibration,identification}/<timestamp>/`, or
`results/` for a plain `--no-archive` run). `--verify` exits non-zero when
the selected verification scope fails or is not evaluated. The default `--verification-scope execution`
checks only finite, consistent fit outputs; prediction acceptance needs
separate validation data and an explicit `--acceptance-profile` (see the
top-level README).

An archived run also holds `reproduction.json`. It records the command
line, the processing the script applies outside the config, the mocap
protocol and data roles (calibration), and the generated files written
elsewhere (results `.npz`, exported URDF), each with its sha256. It ends with
a checklist that names anything missing; `python -m examples.run_record
RUN_DIR` (from the repository root) re-checks an archive. See the
[run archive audit](../../docs/development/run-archive-audit-2026-10-06.md).

`identification.py --wls` refines the OLS base-parameter estimate with
weighted least squares before quality metrics are computed (off by default
for TIAGo — overrides `identification.problem.wls` in the config; use
`--no-wls` to force plain OLS).

Compare two identification runs (e.g. before/after a config change) offline,
with no server:

```python
from figaroh.tools.compare_report import generate_compare_page
generate_compare_page(output_path="results/compare.html")
```

Open `results/compare.html` and load two `identification_verification.json`
files (drag-and-drop or the file picker) — see FIGAROH's
[Reporting & Verification guide](https://thanhndv212.github.io/figaroh-plus/reporting_and_verification/)
for what each report/verdict contains and how the compatibility check works.

## Architecture

### Class Hierarchy
```
BaseCalibration (from FIGAROH)
├── TiagoCalibration
└── TiagoOptimalCalibration

Standalone Classes:
├── TiagoIdentification
└── TiagoOptimalTrajectory
```

### File Structure
```
examples/tiago/
├── calibration.py                     # Combined calibration + export + viz (flags)
├── update_model.py                    # Thin shim → calibration.py --update-model
├── identification.py                  # Dynamic parameter identification
├── optimal_config.py                  # Optimal config generation
├── optimal_trajectory.py              # Optimal trajectory generation
├── wrist_load.py                      # Load and bias of the wrist F/T sensor
├── suspension_identification.py       # [experimental] generalized-base suspension
├── backlash_empirical_surface.py      # [experimental] empirical backlash surface
├── backlash_study.py                  # backlash surface study (#71, validation-level)
├── utils/
│   ├── tiago_tools.py                 # All TIAGo-specific classes
│   ├── simplified_collision_model.py  # Collision geometry
│   ├── cubic_spline.py                # Trajectory generation
│   ├── suspension_data.py             # [experimental] Vicon/force-plate loader
│   ├── suspension_model.py            # [experimental] generalized-base regressor
│   ├── backlash_surface.py            # [experimental] EmpiricalBacklashSurface
│   └── reporting.py                   # [experimental] plots + JSON/HTML reports
├── config/
│   ├── tiago_unified_config.yaml      # Main unified config (default)
│   ├── tiago_suspension_config.yaml   # [experimental] suspension example config
│   ├── tiago_backlash_surface_config.yaml  # [experimental] backlash example config
│   └── archive/                       # Legacy configs
├── data/
│   ├── calibration/
│   │   ├── calibration_results_*.npz  # Timestamped calibration results
│   │   ├── mocap/                     # Raw calibration measurement CSVs
│   │   └── optimal_configurations/    # Generated optimal configs
│   ├── identification/                # Raw identification datasets
│   ├── identification/                # Raw identification datasets
│   ├── suspension/                    # [experimental] Vicon/force-plate log
│   ├── backlash/                      # [experimental] PAL introspection log
│   └── optimal_configurations/        # Generated optimal configs
└── urdf/
    ├── tiago_48_schunk.urdf              # Nominal URDF
    └── tiago_48_schunk_modified_*.urdf   # Timestamped modified URDFs
```

## Results and Validation

### Calibration Results
- **Position Accuracy**: Typically improves from 5-10mm to <1mm
- **Repeatability**: Reduces systematic errors by 80-90%
- **Coverage**: Works across full robot workspace

### Identification Results
- **Parameter Convergence**: Base parameters identified with <5% uncertainty
- **Model Validation**: Torque prediction accuracy >95%
- **Condition Number**: Optimized trajectories achieve 10-100x better conditioning

### Performance Metrics
- **Calibration Time**: Reduced from days to hours
- **Identification Quality**: Improved parameter observability
- **Automation Level**: Minimal manual intervention required

## Troubleshooting

### Common Issues
1. **Convergence Problems**: Check initial parameter guesses
2. **Constraint Violations**: Verify robot limits in configuration
3. **Numerical Issues**: Use regularization for ill-conditioned problems
4. **Data Quality**: Ensure sufficient signal-to-noise ratio

### Best Practices
- Use filtered sensor data
- Validate trajectories before execution
- Check constraint satisfaction
- Monitor condition numbers during optimization

## References

- Nguyen et al. "Improving Operational Accuracy of a Mobile Manipulator by Modeling Geometric and Non-Geometric Parameters" (2024)
- Khalil & Dombre "Modeling, Identification and Control of Robots" (2002)
- Swevers et al. "Optimal Robot Excitation and Identification" (1997)

## License

Licensed under the Apache License, Version 2.0. See LICENSE file for details.

## Contact

For questions or issues, please contact the FIGAROH development team.
