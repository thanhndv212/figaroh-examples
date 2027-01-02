# UR10 Robot Calibration and Identification Framework

This directory contains a comprehensive framework for kinematic calibration and dynamic parameter identification of the Universal Robots UR10 manipulator. The framework implements scientifically validated algorithms for optimal experimental design and parameter estimation.

## Overview

The UR10 framework provides four main capabilities:

1. **Kinematic Calibration** - Corrects systematic geometric errors in the robot model
2. **Dynamic Parameter Identification** - Identifies inertial and friction parameters for accurate dynamic modeling
3. **Optimal Configuration Generation** - Mathematically determines the best robot poses for calibration experiments
4. **Optimal Trajectory Generation** - Creates exciting trajectories that maximize parameter observability for identification

## Tasks and Methodology

### 1. Kinematic Calibration Task (`calibration.py`)

#### Problem Statement
Manufacturing tolerances and assembly errors in industrial robots cause systematic position errors of 5-10mm, making precision tasks impossible. These errors affect:
- Joint zero positions (offset errors)
- Link lengths and orientations (geometric errors)
- Tool center point location (end-effector errors)

#### What This Task Solves
The calibration process uses external measurements to identify and correct kinematic parameter errors:

**Error Sources Addressed**:
- Joint angle offsets from manufacturing tolerances
- Link length variations from nominal CAD values
- Link orientation misalignments between coordinate frames
- End-effector tool parameters and mounting errors

#### Methodology
1. **Data Collection**: Position robot in various configurations and measure end-effector positions with external sensors
2. **Error Modeling**: Model systematic errors as deviations from nominal kinematic parameters
3. **Parameter Estimation**: Use Levenberg-Marquardt optimization to minimize measurement residuals
4. **Validation**: Verify improved accuracy across robot workspace

**Mathematical Foundation**:
```
P_measured = f_kinematics(q, θ_nominal + Δθ) + ε
```
Where:
- `P_measured`: External sensor measurements of end-effector position
- `q`: Joint angles
- `θ_nominal`: Nominal kinematic parameters from CAD
- `Δθ`: Parameter corrections (what we solve for)
- `ε`: Measurement noise

#### Expected Results
- Position accuracy improvement from 5-10mm to <1mm
- Systematic error reduction of 80-90%
- Validated performance across full UR10 workspace
- Corrected kinematic parameters for robot controller

These are design targets, not measured results. The shipped hand-eye data
(`data/calibration.csv`, 23 postures, one session) gives a held-out position
error of about 4 mm for every model in a 5-fold split of that session, with
orientation error improving from 0.57 to 0.40 deg when joint parameters are
fitted. See the [hand-eye note](../../docs/development/ur10-hand-eye.md)
(`hand_eye_heldout.py`, `hand_eye_truth.py`, `hand_eye_reference_run.py`).

---

### 2. Dynamic Parameter Identification Task (`identification.py`)

Read the [dynamic-data contract](data/README.md) before using the bundled CSVs.
Their source clock and generating inertial parameters are not replayable;
current default validation reuses the training trajectory. The
[signal audit](../../docs/development/ur10-signal-audit-2026-10-02.md) records the
observed fit and remaining limits. Expected improvements below are illustrative
objectives, not acceptance results for these files.

The validated reference case (`identification_reference.py --case truth`:
known-truth fixture, physical-consistency-constrained fit, exported and reloaded
URDF) is described in the
[identification reference workflow](../../docs/development/identification-reference-workflow.md).
The log-Cholesky physical fit is compared against OLS and corrected OLS+SDP on
the same fixture by `log_cholesky_benchmark.py` (simulated data; core `devel`
≥ 21994ed): see [LC1](../../docs/development/ur10-log-cholesky-lc1.md).

#### Problem Statement
Accurate dynamic models are essential for:
- High-performance motion control with feedforward compensation
- Energy-efficient trajectory planning and optimization
- Collision detection and safety monitoring systems
- Digital twin applications and realistic simulation

Default robot models from CAD have 20-50% errors in dynamic parameters due to manufacturing variations, cables, sensors, and assembly tolerances.

#### What This Task Solves
**Physical Parameters Identified**:
- Link masses including motors, sensors, cables, and actuators
- Complete 3x3 inertia tensors for each robot link
- Center of mass locations accounting for actual mass distribution
- Joint friction coefficients (viscous and Coulomb friction)
- Motor and gearbox parameters (constants, ratios, efficiencies)

#### Methodology
Dynamic identification uses the fundamental robot dynamics equation:
```
τ = M(q)q̈ + C(q,q̇)q̇ + G(q) + F(q̇)
```

This is rewritten in linear-in-parameters form:
```
τ = W(q, q̇, q̈) × φ
```
Where:
- `τ`: Joint torques (measured from robot)
- `W`: Observation regressor matrix (computed from motion)
- `φ`: Dynamic parameters (unknown, to be identified)

**Process Steps**:
1. **Structural Analysis**: Generate base parameters using QR decomposition to identify minimal observable parameter set
2. **Data Acquisition**: Load joint positions, velocities, and torques from exciting trajectory execution
3. **Signal Processing**: Apply filtering to remove sensor noise and estimate accelerations
4. **Regressor Construction**: Build observation matrix relating robot motion to dynamic parameters
5. **Parameter Estimation**: Solve linear least squares problem for base parameters
6. **Standard Parameter Conversion**: Transform base parameters back to physically meaningful standard parameters
7. **Model Validation**: Compare predicted vs. measured torques to validate identification quality

#### Technical Features
- **Base Parameters**: QR decomposition identifies minimal set of observable parameters
- **Signal Processing**: Handles noisy sensor data with appropriate filtering
- **Condition Number Optimization**: Ensures numerical stability of parameter estimation
- **Standard Parameter Recovery**: Converts identified parameters to physically interpretable values

#### Expected Results
- Dynamic parameter identification with <5% uncertainty
- Torque prediction accuracy >95% on validation trajectories
- Improved tracking performance in high-speed robot motions
- Validated dynamic model suitable for advanced control applications

---

### 3. Optimal Configuration Generation Task (`optimal_config.py`)

#### Problem Statement
Traditional calibration approaches use ad-hoc robot configurations (grid patterns, random poses, engineering intuition). This results in:
- Large number of required measurements (100-500 configurations)
- Poor parameter observability and high uncertainty
- Risk of missing critical parameter dependencies
- Inefficient use of experimental time and resources

#### What This Task Solves
**Optimal Experimental Design**: Mathematically determine the minimum number of robot configurations that provide maximum information about kinematic parameters while guaranteeing parameter observability.

#### Scientific Approach
Uses **D-optimal design** theory from statistics to select configurations that maximize the determinant of the Fisher Information Matrix:

```
maximize: det(R^T R)^(1/n)
subject to: kinematic and geometric constraints
```

Where:
- `R`: Kinematic regressor matrix relating configurations to parameters
- `det()^(1/n)`: Generalized D-optimality criterion
- Higher determinant = better parameter observability and lower uncertainty

#### Methodology
1. **Candidate Generation**: Create large set of feasible UR10 configurations (1000-10000 poses)
2. **Observability Analysis**: For each configuration, compute contribution to parameter observability matrix
3. **Information Matrix Construction**: Build Fisher information matrix quantifying parameter correlations
4. **SOCP Optimization**: Use Second-Order Cone Programming to select optimal subset of configurations
5. **Configuration Selection**: Choose configurations with highest information content weights
6. **Feasibility Validation**: Verify selected poses respect joint limits and collision constraints

#### Mathematical Formulation
- **Variables**: Weight w[i] ∈ [0,1] for each candidate configuration i
- **Objective**: Maximize det(∑ w[i] × R[i]^T × R[i])^(1/n)
- **Constraints**:
  - Sum of weights ≤ 1 (convex combination)
  - Non-negativity of weights
  - Kinematic feasibility of configurations

#### Expected Results
- 70-80% reduction in required measurements (from 100+ to 15-25 poses)
- Guaranteed parameter observability with mathematical proof
- Optimal information content per measurement
- Automated configuration selection eliminating manual design
- Scientific basis for experimental design decisions

---

### 4. Optimal Trajectory Generation Task (`optimal_trajectory.py`)

#### Problem Statement
Dynamic parameter identification requires "exciting" trajectories that:
- Activate all robot dynamics (inertial, Coriolis, gravitational, friction effects)
- Provide good numerical conditioning for parameter estimation
- Respect all robot physical constraints (joint limits, collision avoidance, actuator limits)
- Minimize parameter identification uncertainty

Manual trajectory design is difficult, time-consuming, and often results in poor parameter observability.

#### What This Task Solves
**Optimal Exciting Trajectory Design**: Automatically generate robot motions that maximize dynamic parameter observability while satisfying all physical constraints and ensuring safe execution.

#### Technical Approach
The task formulates trajectory optimization as a constrained optimization problem:

```
minimize: condition_number(W_base(trajectory))
subject to:
- Joint position, velocity, acceleration limits
- Actuator torque and power limits
- Trajectory smoothness requirements (C² continuity)
- Safe execution constraints
```

#### Methodology
1. **Trajectory Parameterization**: Use cubic splines with optimized waypoints for smooth, differentiable motion
2. **Base Parameter Analysis**: Identify minimal set of observable dynamic parameters using structural analysis
3. **Random Search Optimization**: Generate multiple trajectory candidates and select best based on condition number
4. **Constraint Validation**: Ensure all robot physical limitations are respected
5. **Quality Assessment**: Evaluate trajectories using regressor condition number and parameter observability
6. **Iterative Refinement**: Use multiple iterations to find globally optimal trajectory

#### Trajectory Features
- **Smoothness**: C² continuous trajectories safe for robot execution
- **Excitation**: Motions that activate all dynamic coupling effects between joints
- **Feasibility**: Guaranteed satisfaction of all robot constraints
- **Optimality**: Minimized condition number for best numerical parameter estimation
- **Repeatability**: Consistent trajectory generation for experimental reproducibility

#### Constraint Handling
1. **Kinematic Constraints**:
   - Joint position limits: q_min ≤ q(t) ≤ q_max
   - Velocity limits: |q̇(t)| ≤ q̇_max
   - Acceleration limits: |q̈(t)| ≤ q̈_max

2. **Dynamic Constraints**:
   - Torque limits: |τ(t)| ≤ τ_max
   - Power limitations: |τ(t) × q̇(t)| ≤ P_max

3. **Safety Constraints**:
   - Smooth trajectory connections
   - Controlled start/stop conditions
   - Collision-free motion paths

#### Expected Results
- Optimal condition number for dynamic parameter identification
- 10-100x improvement in regressor conditioning compared to manual trajectories
- Guaranteed constraint satisfaction during robot execution
- Automated trajectory design eliminating manual tuning and guesswork
- Validated exciting motions for any UR10 configuration and setup

---

## Installation and Dependencies

### Required Packages
```bash
# Core scientific computing
pip install numpy scipy matplotlib pandas

# Optimization libraries
pip install picos cvxpy cyipopt

# Robotics libraries
pip install pinocchio
```

### FIGAROH Framework
This implementation requires the FIGAROH library:
```bash
cd /path/to/figaroh
pip install -e .
```

## Usage Examples

### Basic Usage Pattern
All scripts follow a consistent pattern for ease of use:

```python
# 1. Load robot model
robot = load_robot("data/robot.urdf", package_dirs="models", load_by_urdf=True)

# 2. Initialize task-specific class
task = TaskClass(robot=robot, config_file="config/ur10_unified_config.yaml")

# 3. Execute main computation
results = task.solve()

# 4. Visualize and save results
task.plot_results()
task.save_results("results/")
```

### Running the Scripts

```bash
# ── Kinematic calibration ────────────────────────────────────────
# Full pipeline: calibrate → plot → save → export → viser viz
python calibration.py

# Your own robot: its URDF and the kinematics file that URDF was generated from
python calibration.py --urdf my_ur10e.urdf --ur-kinematics my_robot_calibration.yaml

# Calibrate only (save timestamped .npz, skip export)
python calibration.py --calibrate-only

# Load saved results → export URDF → verify FK (interactive .npz selection)
python calibration.py --update-model

# Visually validate a previously exported modified URDF
python calibration.py --viz-validation

# Interactive step selection
python calibration.py --interactive

# Equivalent to calibration.py --update-model
python update_model.py

# ── Dynamic parameter identification ────────────────────────────
python identification.py

# Skip the HTML report / verification verdict (both on by default)
python identification.py --no-html-report --no-verify

# Per-asset config with an explicit unit identity for the report/verdict provenance
python identification.py --config config/UR10-007.yaml --verify --html-report

# Refine the OLS base-parameter estimate with weighted least squares
# (off by default for UR10 — overrides identification.problem.wls in the config)
python identification.py --wls

# Skip archiving this run to results/runs/<asset>/identification/<timestamp>/
# (archiving — config snapshot, provenance record, HTML report — is on by default)
python identification.py --no-archive

# ── Both tasks from arrays, without a subclass (core 1.7) ────────
python script_api.py

# ── Only the payload, with a known simulated load (core 1.8) ─────
python payload.py

# ── Optimal configuration generation ─────────────────────────────
python optimal_config.py -n 20

# ── Optimal trajectory generation ───────────────────────────────
python optimal_trajectory.py
```

All saved files are timestamped to avoid overwriting:
- Calibration results: `data/calibration/calibration_results_{ts}.npz`
- Modified URDFs: `urdf/ur10_robot_modified_{ts}.urdf`

### Quality reports & verification

`calibration.py`/`identification.py` write a self-contained HTML diagnostic
report by default (`--html-report`), and `identification.py` also runs scoped
verification and writes a machine-readable verdict (`--verify`, exits non-zero
on FAIL or NOT_EVALUATED). The default `--verification-scope execution` checks
only finite, consistent fit outputs; it is not prediction, physical-model or
export acceptance. Prediction acceptance needs separate validation data and an
explicit `--acceptance-profile` (see the top-level README). Both flags default
to on; `--no-html-report`/`--no-verify` skip them.

To compare two identification runs offline (e.g. two different excitation
trajectories, or before/after a config change), generate the static compare
page once and load any two exported `identification_verification.json`
files into it:

```python
from figaroh.tools.compare_report import generate_compare_page
generate_compare_page(output_path="results/compare.html")
```

See FIGAROH's [Reporting & Verification guide](https://thanhndv212.github.io/figaroh-plus/reporting_and_verification/)
for what the report/verdict contain and how the compare page's compatibility
check works.

## Complete Workflow

### 1. Optimal Experimental Design Phase
```bash
# Generate optimal configurations for calibration
python optimal_config.py -n 15
# Output: results/ur10_optimal_configurations.yaml

# Generate optimal trajectory for identification
python optimal_trajectory.py
# Output: results/ur10_optimal_trajectory.yaml and .csv
```

### 2. Data Collection Phase
- Move UR10 robot to optimal calibration configurations
- Measure end-effector positions with external tracking system
- Execute optimal trajectory and record joint positions, velocities, torques
- Save measurement data in appropriate CSV format

### 3. Parameter Estimation Phase
```bash
# Perform kinematic calibration
python calibration.py
# Output: results/ur10_calibration_results.yaml

# Perform dynamic identification
python identification.py
# Output: results/ur10_identification_results.yaml
```

## File Structure

```
ur10/
├── calibration.py               # Combined calibration + export + viz (flags)
├── update_model.py              # Thin shim → calibration.py --update-model
├── identification.py            # Dynamic identification main script
├── optimal_config.py            # Optimal configuration generation
├── optimal_trajectory.py        # Optimal trajectory generation
├── utils/
│   └── ur10_tools.py            # UR10-specific implementation classes
├── config/
│   └── ur10_unified_config.yaml # UR10 unified config (default)
├── data/
│   ├── calibration/
│   │   └── calibration_results_*.npz   # Timestamped calibration results
│   ├── robot.urdf                  # UR10 robot model
│   ├── ur10_measurements.csv       # Calibration measurement data
│   └── truth/                      # Simulated identification data with a known truth (#21):
│       ├── train.csv / validation.csv  # t, q, dq, ddq, effort at 100 Hz
│       └── ...                         # truth URDF/parameters, waypoints, manifest, protocol
├── urdf/
│   ├── ur10_robot.urdf              # Nominal URDF (default)
│   └── ur10_robot_modified_*.urdf   # Timestamped modified URDFs
├── results/                      # Generated results and outputs
└── README.md                     # This documentation
```

## Configuration

The `config/ur10_unified_config.yaml` file contains all parameters for calibration
and identification, in the unified format (`extends:` + `tasks.*`):

```yaml
extends: "../../templates/manipulator_robot.yaml"
tasks:
  calibration:
    calibration_level: full_params   # Full parameter calibration
    kinematics:
      base_frame: universe           # Reference frame
      tool_frame: wrist_3_link       # End-effector frame
  identification:
    ...
```

## Expected Results

These tools provide scientifically validated improvements to UR10 performance:

- **Accuracy**: Position errors reduced from 5-10mm to <1mm through calibration
- **Control Performance**: >95% torque prediction accuracy with identified dynamic models
- **Efficiency**: 70-80% reduction in experimental time through optimal design
- **Reliability**: Mathematical guarantees on parameter observability and estimation quality
- **Automation**: Minimal manual intervention required for complex optimization problems

## Scientific References

- Khalil & Dombre "Modeling, Identification and Control of Robots" (2002)
- Swevers et al. "Optimal Robot Excitation and Identification" (1997)
- Gautier & Khalil "Exciting Trajectories for Dynamic Identification" (1991)
- Pham et al. "Robot Calibration using D-optimal Experimental Design" (2019)

## License

Licensed under the Apache License, Version 2.0. See LICENSE file for details.

## Contact

For questions or issues, please contact the FIGAROH development team.

### Calibration export fidelity

With FIGAROH 1.3.1 the full calibration command reloads the URDF and the
unfiltered PAL YAML on the 23 retained wrist postures. It reapplies the camera
and marker transforms outside the robot files. The export stage in
`stages.json` records maximum position and orientation differences from the
solved poses. Exceeding 1e-9 m or 1e-9 rad exits nonzero. The nominal FK
comparison measures correction size, and fit residuals measure agreement
with observations. This check provides no independent hardware evidence.

With FIGAROH 1.5 or later the command also writes `ur_kinematics.yaml` to the
run directory and checks it on the same postures. The UR ROS 2 description and
driver read this file (`kinematics_params_file`). Its `hash` is copied from the
input file. The bundled URDF uses the description's default UR10e file, which
isn't extracted from a robot: the driver warns when its hash differs from the
robot's. For your robot, calibrate a URDF generated from the file extracted from
it, and pass that file with `--ur-kinematics`.
The driver compares only the hash, so it can't tell the calibrated file from the
extracted one: keep both. The camera and marker transforms aren't in the file.
`--no-ur-kinematics` skips it.

Use `--no-geometric-calibration-yaml --no-ur-kinematics` for URDF-only
verification.
The conservative YAML omits some corrections and is excluded from parity.
`--calibrate-only` skips URDF, PAL and UR output. `--update-model` can export
saved NPZ results but lacks the solved model for pose verification. This
workflow and core 1.3.0 report fidelity as `NOT_EVALUATED`.
