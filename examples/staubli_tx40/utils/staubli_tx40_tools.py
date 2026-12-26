# Copyright [2021-2026] Thanh Nguyen
# Copyright [2022-2024] [CNRS, Toward SAS]

# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at

# http://www.apache.org/licenses/LICENSE-2.0

# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Staubli TX40 robot tools using the new base classes and infrastructure.
This demonstrates how the Staubli TX40 implementation is refactored
to use the generalized base classes with improved error handling
and configuration management.
"""

from __future__ import annotations

import os

import numpy as np
import pandas as pd

# Import base classes from figaroh
from figaroh.calibration.base_calibration import BaseCalibration
from figaroh.calibration.calibration_tools import calc_updated_fkm
from figaroh.identification.base_identification import BaseIdentification
from figaroh.identification.identification_tools import (
    add_standard_additional_parameters,
    get_standard_parameters,
)
from figaroh.optimal.base_optimal_trajectory import (
    BaseOptimalTrajectory,
    BaseTrajectoryIPOPTProblem,
)
from figaroh.tools.qrdecomposition import TOL_QR, QRDecomposer
from figaroh.tools.regressor import (
    build_regressor_basic,
    build_regressor_reduced,
    get_index_eliminate,
)
from figaroh.utils.cubic_spline import CubicSpline, WaypointsGeneration
from figaroh.utils.error_handling import (
    validate_input_data,
    DataProcessingError,
)

from examples.candidate_postures import SampledOptimalCalibration


class TX40Calibration(BaseCalibration):
    """Staubli TX40 geometric calibration from 6-DOF tool poses.

    There is no recorded TX40 calibration data; the class is exercised on
    simulated measurements (``calibration_truth.py``).
    """

    def __init__(
        self,
        robot,
        config_file: str = "config/staubli_tx40_unified_config.yaml",
        del_list=None,
    ) -> None:
        super().__init__(robot, config_file, del_list or [])

    def cost_function(self, var: np.ndarray) -> np.ndarray:
        """SE(3) log-map residual of the tool pose, position in m and
        orientation in rad weighted 1 : 0.5 (as the UR10)."""
        PEEe = calc_updated_fkm(
            self.model, self.data, var, self.q_measured, self.calib_config
        )
        raw = self._compute_logmap_residuals(self.PEE_measured, PEEe)
        return self.apply_measurement_weighting(raw, pos_weight=1.0, orient_weight=0.5)


class TX40Identification(BaseIdentification):
    """Staubli TX40-specific dynamic parameter identification class."""

    def __init__(self, robot, config_file: str = "config/staubli_tx40_unified_config.yaml") -> None:  # type: ignore[override]
        """Initialize TX40 identification with robot model and configuration.

        Args:
            robot: Staubli TX40 robot model loaded with FIGAROH
            config_file: Path to TX40 configuration YAML file
        """
        super().__init__(robot, config_file)
        print("TX40Identification initialized for TX40 robot")

        # TX40-specific active joints — read from config if available,
        # fall back to hardcoded list for backward compatibility
        config_active_joints = self.identif_config.get("active_joints")
        if config_active_joints:
            self.active_joints = config_active_joints
        else:
            self.active_joints = [
                "joint_1",
                "joint_2",
                "joint_3",
                "joint_4",
                "joint_5",
                "joint_6",
            ]

        # Ensure active_joints is set in identif_config for base class use
        self.identif_config["active_joints"] = self.active_joints

        # Calculate joint IDs and indices properly
        act_Jid = [self.robot.model.getJointId(i) for i in self.active_joints]
        act_J = [self.robot.model.joints[jid] for jid in act_Jid]
        act_idxq = [J.idx_q for J in act_J]
        act_idxv = [J.idx_v for J in act_J]

        # Store in identif_config for base class compatibility
        self.identif_config["act_Jid"] = act_Jid
        self.identif_config["act_J"] = act_J
        self.identif_config["act_idxq"] = act_idxq
        self.identif_config["act_idxv"] = act_idxv

        # Legacy compatibility
        idx_act_joints = [jid - 1 for jid in act_Jid]
        self.identif_config["idx_act_joints"] = idx_act_joints

        # TX40-specific filter parameters
        self.filter_config = {
            "differentiation_method": "gradient",
            "filter_params": {
                "nbutter": 4,
                "f_butter": self.identif_config.get(
                    "cut_off_frequency_butterworth", 100.0
                ),
                "f_sample": 1 / self.identif_config["ts"],
            },
        }

    @validate_input_data
    def load_trajectory_data(  # type: ignore[override]
        self, data_source: str = None
    ) -> dict:
        """Load and process CSV data for Staubli TX40 robot.

        Args:
            data_source: Optional directory override. When given, the
                same filenames ("curr_data.csv" / "pos_read_data.csv")
                are read from this directory instead of "data/" — e.g.
                to load a held-out validation set via
                ``identif_config["validation_data_file"]``.
        """
        data_dir = data_source or "data"
        try:
            # Load current (torque) and position data
            curr_data = pd.read_csv(os.path.join(data_dir, "curr_data.csv")).to_numpy()
            pos_data = pd.read_csv(
                os.path.join(data_dir, "pos_read_data.csv")
            ).to_numpy()

            # Validate sizes of loaded data
            if curr_data.shape != pos_data.shape:
                msg = (
                    f"Data size mismatch: curr_data has {curr_data.shape} "
                    f"samples, pos_data has {pos_data.shape} samples"
                )
                raise ValueError(msg)

            # Create timestamp array based on sampling time
            n_samples = pos_data.shape[0]
            timestamps = np.linspace(
                0, n_samples * self.identif_config["ts"], n_samples
            ).reshape(-1, 1)

            # Store raw motor encoder positions and current data
            self.raw_data = {
                "timestamps": timestamps,
                "positions": pos_data,  # Motor encoder positions
                "velocities": None,  # Will be computed from positions
                "accelerations": None,  # Will be computed from velocities
                "torques": curr_data,  # Motor currents
            }
            return self.raw_data

        except Exception as e:
            if "DataProcessingError" in globals():
                raise DataProcessingError(f"Failed to load TX40 data: {e}")
            else:
                raise e

    def process_kinematics_data(self, filter_config: dict | None = None) -> None:
        """Apply TX40-specific filtering to data."""
        # TX40-specific filter parameters
        filter_config = self.filter_config

        # Convert motor positions to joint positions
        self._convert_motor_to_joint_positions()
        print("Position shape:", self.raw_data["positions"].shape)
        # Apply filtering to kinematics data
        self.filter_kinematics_data(filter_config)

    def _convert_motor_to_joint_positions(self):
        """Convert motor encoder positions to joint positions with
        TX40-specific coupling and calibration offsets.

        This method handles:
        - Reduction ratio matrix creation with coupling terms
        - Motor-to-joint position conversion
        - Joint-specific offset calibrations

        Side Effects:
            Updates self.raw_data["positions"] with converted joint positions
        """
        # Get reduction ratios from configuration
        reduction_ratios = self.identif_config["reduction_ratio"]

        # Create reduction ratio matrix for positions
        reduction_matrix = np.diag(
            [
                reduction_ratios[0],
                reduction_ratios[1],
                reduction_ratios[2],
                reduction_ratios[3],
                reduction_ratios[4],
                reduction_ratios[5],
            ]
        )

        # Add TX40-specific coupling between joints 5 and 4 for positions
        reduction_matrix[5, 4] = reduction_ratios[5]  # Coupling term

        # Convert motor positions to joint positions
        joint_positions = np.dot(
            np.linalg.inv(reduction_matrix), self.raw_data["positions"].T
        )
        joint_positions = joint_positions.T

        # Apply TX40-specific joint offsets
        joint_positions[:, 1] += -np.pi / 2  # Joint 2 offset
        joint_positions[:, 2] += np.pi / 2  # Joint 3 offset

        # Update raw data with converted positions
        self.raw_data["positions"] = joint_positions

    def process_torque_data(self) -> np.ndarray:
        """Process torque data with TX40-specific motor torque conversion."""
        filter_config = self.filter_config
        # Get reduction ratios from config
        reduction_ratios = self.identif_config["reduction_ratio"]

        # Create reduction ratio matrix for torques
        # Note: TX40 has coupling between joints 4 and 5
        red_tau = np.diag(
            [
                reduction_ratios[0],
                reduction_ratios[1],
                reduction_ratios[2],
                reduction_ratios[3],
                reduction_ratios[4],
                reduction_ratios[5],
            ]
        )
        red_tau[4, 5] = reduction_ratios[5]  # Coupling term

        # Convert motor torques to joint torques
        tau_T = np.dot(red_tau, self.raw_data["torques"].T)
        tau_processed = tau_T.T

        # Remove border effects
        self.processed_data["torques"] = self._remove_border_effects(
            tau_processed, filter_config["filter_params"]
        )

        # Apply the same window to kinematics: shortening only at the tail
        # pairs torque sample i + nbord with state sample i.
        for key in ("timestamps", "positions", "velocities", "accelerations"):
            self.processed_data[key] = self._remove_border_effects(
                self.processed_data[key], filter_config["filter_params"]
            )
        self._sync_torque_w_kinematics()

        return self.processed_data["torques"]

    def _remove_border_effects(self, tau_processed, filter_params):
        """This function removes border effects from torque data.

        Args:
            tau_processed: Processed torque data array
            filter_params: Dictionary containing filter parameters

        Returns:
            ndarray: Torque data synchronized with kinematic data
        """
        # Remove both ends to prevent border effect after differentiation
        nbutter = filter_params.get("nbutter", 4)
        nbord = 5 * nbutter
        tau_processed = np.delete(tau_processed, np.s_[0:nbord], axis=0)
        tau_processed = np.delete(tau_processed, np.s_[-nbord:], axis=0)
        return tau_processed

    def _sync_torque_w_kinematics(self):
        """Synchronize torque data with kinematic data."""
        # Ensure torque data matches kinematic data length exactly
        current_kinematic_length = self.processed_data["positions"].shape[0]
        if self.processed_data["torques"].shape[0] != current_kinematic_length:
            # Trim both datasets to match the shorter length
            min_length = min(
                self.processed_data["torques"].shape[0], current_kinematic_length
            )
            self.processed_data["torques"] = self.processed_data["torques"][
                :min_length, :
            ]

            # Also trim kinematic data to match
            kinematic_keys = ["timestamps", "positions", "velocities", "accelerations"]
            for key in kinematic_keys:
                if key in self.processed_data:
                    self.processed_data[key] = self.processed_data[key][:min_length, :]

    def add_additional_parameters(self) -> None:
        """Add additional parameters specific to TX40 and recalculate dynamic regressor."""
        # Add coupling parameters if present
        if self.identif_config.get("has_coupled_wrist", False):
            self.standard_parameter["Iam6"] = float(self.identif_config["Iam6"])
            self.standard_parameter["fvm6"] = float(self.identif_config["fvm6"])
            self.standard_parameter["fsm6"] = float(self.identif_config["fsm6"])
            for key, value in self.standard_parameter.items():
                if isinstance(value, str):
                    self.standard_parameter[key] = float(value)
            self.dynamic_regressor = self._add_coupling(
                self.dynamic_regressor,
                self.model,
                self.data,
                self.num_samples,
                self.model.nq,
                self.model.nv,
                self.model.njoints,
                self.processed_data["positions"],
                self.processed_data["velocities"],
                self.processed_data["accelerations"],
            )

    def _add_coupling(self, W, model, data, N, nq, nv, njoints, q, v, a):
        """Add TX40-specific wrist coupling to regressor matrix.

        This method adds coupling terms for the TX40 robot's wrist joints
        (joints 4, 5, and 6) to account for mechanical coupling effects.

        Args:
            W: Regressor matrix
            model: Robot model
            data: Robot data
            N: Number of samples
            nq: Number of position variables
            nv: Number of velocity variables
            njoints: Number of joints
            q: Joint positions
            v: Joint velocities
            a: Joint accelerations

        Returns:
            ndarray: Regressor matrix with coupling terms added
        """
        return add_wrist_coupling(W, N, v, a)


def add_wrist_coupling(W, N, v, a):
    """Append the coupled-wrist columns (``Iam6``, ``fvm6``, ``fsm6``).

    Joint 5's rows get joint 6's acceleration and velocity, joint 6's rows
    joint 5's, and both the Coulomb term ``sign(v5 + v6)``. ``W`` is
    joint-major with ``N`` samples per joint.
    """
    v, a = np.asarray(v), np.asarray(a)
    W = np.c_[W, np.zeros([W.shape[0], 3])]
    sign = np.sign(v[:N, 4] + v[:N, 5])
    W[4 * N : 5 * N, -3:] = np.c_[a[:N, 5], v[:N, 5], sign]
    W[5 * N : 6 * N, -3:] = np.c_[a[:N, 4], v[:N, 4], sign]
    return W


class TX40OptimalCalibration(SampledOptimalCalibration):
    """TX40 calibration posture design over sampled candidates.

    There is no recorded candidate pool for the TX40, so candidates are
    drawn uniformly over joints 1-6 within the URDF limits. Self-collision is
    checked between non-adjacent links; the URDF has no floor or cell, so the
    selected postures still need checking against the real installation.
    """

    collision = "non_adjacent"

    def __init__(
        self,
        robot,
        config_file: str = "config/staubli_tx40_unified_config.yaml",
        n_candidates: int = 1000,
        seed: int = 0,
    ) -> None:
        super().__init__(robot, config_file, n_candidates=n_candidates, seed=seed)


class TX40OptimalTrajectory(BaseOptimalTrajectory):
    """Condition-number-optimal excitation for the TX40 identification model.

    Two changes from core's base class, both so that the objective is the
    condition number of the regressor ``TX40Identification`` fits:

    - the regressor carries the coupled-wrist columns when
      ``has_coupled_wrist`` is set;
    - base columns are chosen by ``QRDecomposer`` with a relative tolerance.
      Core's trajectory path uses an absolute 1e-8 and keeps ``Izz_joint_2``
      next to ``Ia_joint_2``: joint 2's axis is perpendicular to joint 1's,
      so both columns are q̈2 in τ2 and their QR pivot is round-off
      (about 1e-8 against 44). Kept, it pins the condition number near 1e13
      whatever the trajectory.
    """

    qr_relative_tolerance = 1e-10

    def __init__(
        self,
        robot,
        active_joints,
        config_file: str = "config/staubli_tx40_unified_config.yaml",
        rng=None,
    ) -> None:
        super().__init__(robot, active_joints, config_file, rng=rng)
        ps = self.identif_config
        ps["active_joints"] = list(active_joints)
        ps["act_Jid"] = [self.model.getJointId(j) for j in active_joints]
        ps["act_J"] = [self.model.joints[jid] for jid in ps["act_Jid"]]
        ps["act_idxq"] = [J.idx_q for J in ps["act_J"]]
        ps["act_idxv"] = [J.idx_v for J in ps["act_J"]]

    def initialize(self) -> None:
        super().initialize()
        self.idx_e, self.idx_b = self._identification_base_indices()
        self.logger.info(f"TX40 trajectory design: {len(self.idx_b)} base parameters")

    def _full_regressor(self, q, v, a) -> np.ndarray:
        W = build_regressor_basic(self.robot, q, v, a, self.identif_config)
        if self.identif_config.get("has_coupled_wrist", False):
            W = add_wrist_coupling(W, np.asarray(q).shape[0], v, a)
        return W

    def _standard_parameters(self) -> dict:
        std = get_standard_parameters(self.model, self.identif_config)
        std.update(add_standard_additional_parameters(self.model, self.identif_config))
        if self.identif_config.get("has_coupled_wrist", False):
            for name in ("Iam6", "fvm6", "fsm6"):
                std[name] = float(self.identif_config[name])
        return std

    def _identification_base_indices(self):
        """Base columns from a random trajectory, as core, but chosen with
        the identification's relative QR tolerance."""
        n_wps, freq = 100, 100
        CB = CubicSpline(self.robot, n_wps, self.active_joints)
        WP = WaypointsGeneration(self.robot, n_wps, self.active_joints, rng=self.rng)
        WP.gen_rand_pool(self.soft_lim_pool)
        wps, vel_wps, acc_wps = WP.gen_rand_wp()
        tps = np.matrix([0.5 * i for i in range(n_wps)]).transpose()
        _, q, v, a = CB.get_full_config(freq, tps, wps, vel_wps, acc_wps)

        std = self._standard_parameters()
        W = self._full_regressor(q, v, a)
        idx_e, params_r = get_index_eliminate(W, std, tol_e=0.001)
        idx_e = np.array(idx_e, dtype=int)
        W_e = build_regressor_reduced(W, idx_e)
        dec = QRDecomposer(
            tolerance=TOL_QR, relative_tolerance=self.qr_relative_tolerance
        )
        dec.double_decomposition(np.zeros(W_e.shape[0]), W_e, params_r, std)
        return idx_e, np.array(dec.get_base_indices(), dtype=int)

    def _stack_base_regressors(self, q, v, a, W_stack=None) -> np.ndarray:
        W = self._full_regressor(q, v, a)
        W_b = build_regressor_reduced(W, self.idx_e)[:, self.idx_b]
        if isinstance(W_stack, np.ndarray):
            W_b = np.vstack((W_stack, W_b))
        return W_b

    def create_ipopt_problem(
        self,
        n_joints,
        n_wps,
        Ns,
        tps,
        vel_wps,
        acc_wps,
        wp_init,
        vel_wp_init,
        acc_wp_init,
        W_stack,
    ) -> BaseTrajectoryIPOPTProblem:
        return BaseTrajectoryIPOPTProblem(
            self,
            n_joints,
            n_wps,
            Ns,
            tps,
            vel_wps,
            acc_wps,
            wp_init,
            vel_wp_init,
            acc_wp_init,
            W_stack,
            "TX40TrajectoryOptimization",
        )
