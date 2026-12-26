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

"""Serialization and fitted-pose checks for geometric calibration CLIs."""

from __future__ import annotations

import datetime
from pathlib import Path

import numpy as np

from figaroh.tools import export_validation
from figaroh.tools.export_validation import URDFComparison
from figaroh.tools.geometric_calibration_export import export_geometric_calibration_yaml
from figaroh.tools.run_archive import archive_run, compute_run_dir
from figaroh.tools.stages import record_stage
from figaroh.tools.urdf_exporter import export_urdf, frame_settings_doc

try:
    from figaroh.tools.ur_kinematics_export import export_ur_kinematics_yaml
except ImportError:  # figaroh < 1.5
    export_ur_kinematics_yaml = None


def export_with_verification(
    params: dict,
    nominal_urdf: str | Path,
    *,
    output_path: str | Path | None = None,
    calibration_type: str = "mocap",
    verbose: bool = False,
) -> tuple[str, URDFComparison, object]:
    """Export URDF with joint-level params and verify via URDFComparison.

    Args:
        params: Dict of {param_name: value} (joint + frame params).
                Frame params are auto-detected and NOT applied.
        nominal_urdf: Path to the nominal URDF.
        output_path: Path for modified URDF.  If None, generates
                     a timestamped path: urdf/<stem>_modified_<ts>.urdf.
        calibration_type: Passed to frame_settings_doc().
        verbose: Enable verbose logging.

    Returns:
        (modified_urdf_path, comparison, errors) where *errors* is a
        FkConsistencyResult from ``comparison.fk_consistency_check()``.
    """
    nominal_path = Path(nominal_urdf)

    # Generate timestamped output path if none provided
    if output_path is None:
        stem = nominal_path.stem
        ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        output_path = str(nominal_path.parent / f"{stem}_modified_{ts}.urdf")

    target = Path(output_path)
    if target.resolve() == nominal_path.resolve() or (
        target.exists() and target.samefile(nominal_path)
    ):
        raise ValueError(f"Refusing to overwrite nominal URDF: {nominal_path}")

    # Export URDF — export_urdf() auto-splits joint vs frame params
    modified_path = export_urdf(
        str(nominal_path),
        params,
        output_path=str(output_path),
        verbose=verbose,
    )

    # Show metrology frame documentation
    frame_settings_doc(calibration_type=calibration_type, verbose=verbose)

    # Print metrology-frame params (not auto-applied)
    frame_params = {
        k: v for k, v in params.items() if k.startswith(("base_", "pEE", "phiEE"))
    }
    if frame_params:
        print("\nMetrology frame parameters (NOT auto-applied to URDF):")
        for k, v in sorted(frame_params.items()):
            print(f"  {k} = {v:.6f}")
        print(
            "  → These define the calibration-setup transform and must be\n"
            "    configured in your controller or pipeline. See\n"
            "    frame_settings_doc() for defaults and explanations."
        )
    else:
        print("\nNo metrology frame parameters in calibration result.")

    print("Correction magnitude (nominal vs. exported URDF)")
    print("=" * 60)
    comp = URDFComparison(str(nominal_path), modified_path)
    errors = comp.fk_consistency_check(n_samples=200)
    print(f"  Position RMSE:    {errors.rmse_position * 1000:.2f} mm")
    print(f"  Orientation RMSE: {errors.rmse_orientation * 180 / np.pi:.4f} deg")
    print(f"  Max position:     {errors.max_position * 1000:.2f} mm")
    print(f"  Max orientation:  {errors.max_orientation * 180 / np.pi:.4f} deg")
    print(f"  (samples: {len(errors.per_sample)})")

    return modified_path, comp, errors


def saved_parameters(path):
    """Load new export values or the fitted vector from a pre-1.3.1 example."""
    with np.load(path) as data:
        if "export_names" in data:
            params = dict(zip(data["export_names"], data["export_values"]))
        else:
            params = dict(zip(data["param_names"], data["result"]))
    print("Export fidelity: NOT_EVALUATED (saved NPZ lacks the solved model)")
    return params


def _verify(fit, nominal, urdf, pal, ur=None):
    """Check actual files on retained postures, independently of nominal FK."""
    verify = getattr(export_validation, "verify_calibration_export", None)
    if verify is None:
        reason = "Full-pose verification requires figaroh >= 1.3.1"
        record_stage(fit, "export", "not_run", reason)
        print(f"Export fidelity: NOT_EVALUATED ({reason})")
        return
    # Cores before 1.5 don't know ur_kinematics, and never write that file.
    extra = {} if ur is None else {"ur_kinematics": ur}
    result = verify(
        fit,
        nominal_urdf=nominal,
        exported_urdf=urdf,
        pal_yaml=pal,
        configurations=fit.q_measured,
        atol_position=1e-9,
        atol_orientation=1e-9,
        **extra,
    )
    print(f"Export fidelity against fitted FK ({result.n_samples} postures)")
    for name, errors in (
        ("URDF", result.urdf),
        ("PAL YAML", result.pal),
        ("UR kinematics", getattr(result, "ur", None)),
    ):
        if errors is not None:
            print(
                f"  {name} max position {errors.max_position:.3e} m, "
                f"max orientation {errors.max_orientation:.3e} rad"
            )
    if not result.passed:
        raise ValueError("Export fidelity: FAIL")
    print("Export fidelity: PASS")


def _write_ur_kinematics(fit, nominal_kinematics, path, robot):
    """Write the UR driver's kinematics file, or say why it isn't written."""
    if export_ur_kinematics_yaml is None:
        print("UR kinematics file: not written (requires figaroh >= 1.5)")
        return None
    export_ur_kinematics_yaml(
        fit,
        str(path),
        nominal_kinematics=str(nominal_kinematics),
        header_comment=f"{robot} calibration",
    )
    print(f"UR kinematics file written to: {path}")
    return path


def finish_calibration(
    fit,
    nominal,
    *,
    robot,
    saved_path,
    export,
    output_path,
    write_pal,
    html_report,
    archive,
    verbose,
    ur_kinematics=None,
):
    """Keep the original fit for diagnostics and use joint corrections for export.

    ``ur_kinematics`` is the kinematics file of the nominal arm, for a Universal
    Robots arm only. The calibrated one is written to the run directory.
    """
    write_pal = export and write_pal
    write_ur = export and ur_kinematics is not None
    needs_dir = html_report or archive or write_pal or write_ur
    run_dir = compute_run_dir(fit) if needs_dir else None
    modified = comparison = None
    try:
        fit.require_exportable()
        params = {**fit.joint_corrections(), **fit.metrology_frames()}
        saved_path.parent.mkdir(parents=True, exist_ok=True)
        np.savez(
            saved_path,
            result=fit.var_,
            param_names=fit.calib_config["param_name"],
            export_names=list(params),
            export_values=list(params.values()),
        )
        print(f"Calibration results saved to {saved_path}")
        if export:
            pal = None
            if write_pal:
                pal = run_dir / "master_calibration.yaml"
                export_geometric_calibration_yaml(
                    fit,
                    str(pal),
                    nominal_urdf=str(nominal),
                    header_comment=f"{robot} calibration -- full",
                )
                export_geometric_calibration_yaml(
                    fit,
                    str(run_dir / "master_calibration_conservative.yaml"),
                    nominal_urdf=str(nominal),
                    min_sigma=2.0,
                    header_comment=f"{robot} calibration -- conservative (>=2sigma)",
                )
            ur = None
            if write_ur:
                ur = _write_ur_kinematics(
                    fit, ur_kinematics, run_dir / "ur_kinematics.yaml", robot
                )
            modified, comparison, _ = export_with_verification(
                params,
                nominal,
                output_path=output_path,
                verbose=verbose,
            )
            _verify(fit, nominal, modified, pal, ur)
    except Exception as exc:
        # The core records verification failures, but writing can fail earlier.
        if export and not any(
            s.stage == "export" and s.status == "failed" for s in fit.stages
        ):
            record_stage(fit, "export", "failed", str(exc))
        raise
    finally:
        if html_report:
            fit.export_html_report(output_path=str(run_dir / "report.html"))
        if archive:
            archive_run(fit, run_dir)
        if run_dir:
            print(f"Results written to: {run_dir}")
    return modified, comparison
