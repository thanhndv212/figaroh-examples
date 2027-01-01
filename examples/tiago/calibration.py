# Copyright [2021-2027] Thanh Nguyen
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
TIAGo calibration, URDF update, and validation — all-in-one entry-point.

Modes::

    # Full pipeline: calibrate → plot → save → export → viser viz
    python calibration.py

    # Calibrate only (save results with timestamp, skip export)
    python calibration.py --calibrate-only

    # Load saved results → export URDF → verify FK
    python calibration.py --update-model

    # Visually validate a previously exported modified URDF
    python calibration.py --viz-validation
    python calibration.py --viz-validation --model path/to/modified.urdf

    # Interactive step selection
    python calibration.py --interactive

Run ``python calibration.py --help`` for all available flags.
"""

from __future__ import annotations

import argparse
import datetime
import logging
import os
import re
import sys
from pathlib import Path

import numpy as np

# Add project root to path for imports (prefer `pip install -e .` instead)
project_root = Path(__file__).parents[2]
if str(project_root) not in sys.path:
    sys.path.insert(0, str(project_root))

from examples.tiago.export_fidelity import verify_files  # noqa: E402
from figaroh.tools.stages import record_stage  # noqa: E402
from examples.tiago.utils.tiago_tools import TiagoCalibration  # noqa: E402
from figaroh.tools.robot import load_robot  # noqa: E402
from figaroh.tools.run_archive import archive_run, compute_run_dir  # noqa: E402
from figaroh.tools.urdf_exporter import (  # noqa: E402
    export_urdf,
    frame_settings_doc,
)
from figaroh.tools.export_validation import URDFComparison  # noqa: E402
from figaroh.tools.geometric_calibration_export import (  # noqa: E402
    export_geometric_calibration_yaml,
)
from examples.run_record import (  # noqa: E402
    describe_file,
    write_reproduction_record,
)
from examples.verification import add_verification_args, run_verification  # noqa: E402

logger = logging.getLogger(__name__)

DATA_DIR = "data/calibration"
PROTOCOL = "data/calibration/mocap/protocol.yaml"
URDF_STEM = "tiago_48_schunk"  # stem for discovering modified URDFs


# ── Timestamp and file discovery helpers ────────────────────────────


def _timestamp_str() -> str:
    """Return a compact timestamp string for filenames (YYYYMMDD_HHMMSS)."""
    return datetime.datetime.now().strftime("%Y%m%d_%H%M%S")


def _discover_npz_files(data_dir: str = DATA_DIR) -> list[Path]:
    """Return sorted list of calibration .npz files, newest last."""
    files = sorted(Path(data_dir).glob("calibration_results_*.npz"))
    if not files:
        # Legacy: timestamped files in flat data/
        files = sorted(Path("data").glob("calibration_results_*.npz"))
    if not files:
        # Legacy: non-timestamped in new or old dir
        for p in [
            Path(data_dir) / "calibration_results.npz",
            Path("data") / "calibration_results.npz",
        ]:
            if p.exists():
                files = [p]
                break
    return files


def _discover_modified_urdf_files(stem: str = URDF_STEM) -> list[Path]:
    """Return sorted list of modified URDF files, newest last."""
    files = sorted(Path("urdf").glob(f"{stem}_modified_*.urdf"))
    if not files:
        legacy = Path(f"urdf/{stem}_modified.urdf")
        if legacy.exists():
            files = [legacy]
    return files


def _select_npz(data_dir: str = DATA_DIR) -> str:
    """Select a calibration .npz file. Interactive if TTY, else latest."""
    files = _discover_npz_files(data_dir)
    if not files:
        print(
            f"Error: No calibration results found in {data_dir}/ or data/.",
            file=sys.stderr,
        )
        print(
            "  Run `python calibration.py --calibrate-only` first.",
            file=sys.stderr,
        )
        sys.exit(1)

    if not sys.stdin.isatty():
        return str(files[-1])  # non-interactive → latest

    print("\nAvailable calibration results:")
    print(f"  [0]  {files[-1].name}  (latest)")
    for i, f in enumerate(files):
        if f != files[-1]:
            info = ""
            try:
                d = np.load(f)
                info = f"  ({len(d.get('param_names', []))} params)"
            except Exception:
                pass
            print(f"  [{i + 1}]  {f.name}{info}")
    prompt = f"Select result [0-{len(files)}], default=0: "
    choice = input(prompt).strip()
    idx = int(choice) if choice else 0
    return str(files[-1] if idx == 0 else files[idx - 1])


def _select_modified_urdf(stem: str = URDF_STEM) -> str:
    """Select a modified URDF. Interactive if TTY, else latest."""
    files = _discover_modified_urdf_files(stem)
    if not files:
        print(
            f"Error: No modified URDFs found matching 'urdf/{stem}_modified_*'.",
            file=sys.stderr,
        )
        print(
            "  Run `python calibration.py` or `--update-model` first.",
            file=sys.stderr,
        )
        sys.exit(1)

    if not sys.stdin.isatty():
        return str(files[-1])

    print("\nAvailable modified URDFs:")
    print(f"  [0]  {files[-1].name}  (latest)")
    for i, f in enumerate(files):
        if f != files[-1]:
            print(f"  [{i + 1}]  {f.name}")
    prompt = f"Select model [0-{len(files)}], default=0: "
    choice = input(prompt).strip()
    idx = int(choice) if choice else 0
    return str(files[-1] if idx == 0 else files[idx - 1])


# ── Step selection (--interactive) ──────────────────────────────────


def _select_steps() -> list[str]:
    """Prompt user which steps to include. Returns list of step keys."""
    steps_info = [
        ("calibrate", "Calibration (required if no saved results exist)"),
        ("export", "Export URDF"),
        ("verify", "URDF Consistency"),
        ("viz", "Viser Visualization"),
    ]
    print("\nSelect steps to include (comma-separated numbers, 'all', or 'done'):")
    for i, (key, desc) in enumerate(steps_info, 1):
        print(f"  [{i}] {desc}")
    print()
    choice = input("Steps: ").strip().lower()

    if choice == "all":
        return [s[0] for s in steps_info]
    if not choice:
        return [s[0] for s in steps_info]  # default = all

    selected = []
    try:
        for token in re.split(r"[,\s]+", choice):
            token = token.strip()
            if not token:
                continue
            idx = int(token) - 1
            if 0 <= idx < len(steps_info):
                selected.append(steps_info[idx][0])
    except ValueError:
        print(f"Invalid input: {choice}. Running all steps.")
        return [s[0] for s in steps_info]
    return selected


# ── Parsing ─────────────────────────────────────────────────────────


def parse_args() -> argparse.Namespace:
    """Parse command-line arguments."""
    parser = argparse.ArgumentParser(
        description=(
            "TIAGo calibration, URDF update, and validation — all-in-one entry-point. "
            "Default mode runs the full pipeline: calibrate → plot → save → export → "
            "visualize."
        ),
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=(
            "Modes:\n"
            "  (default)         Full pipeline: calibrate, plot, save, export, viz\n"
            "  --calibrate-only  Calibrate + plot + save (no export, no viz)\n"
            "  --update-model    Load saved results → export URDF → verify FK\n"
            "  --viz-validation  Visually validate a previously exported URDF\n"
            "  --interactive     Select which steps to run interactively\n"
            "\n"
            "All saved files are timestamped to avoid overwriting.\n"
            "Use --model <path> with --viz-validation to skip file selection."
        ),
    )
    parser.add_argument(
        "--config",
        type=str,
        default="config/tiago_unified_config.yaml",
        help="Path to unified config YAML file (default: %(default)s)",
    )
    parser.add_argument(
        "--urdf",
        type=str,
        default="urdf/tiago_48_schunk.urdf",
        help="Path to robot URDF file (nominal model) (default: %(default)s)",
    )
    parser.add_argument(
        "--output",
        type=str,
        default=None,
        help=(
            "Output path for modified URDF in export mode. "
            "Default: urdf/<stem>_modified_<timestamp>.urdf"
        ),
    )
    parser.add_argument(
        "--update-model",
        action="store_true",
        help=(
            "Load saved calibration results → export URDF → verify FK. "
            "Prompts to select which .npz file to use (interactive) or "
            "picks the latest (non-TTY)."
        ),
    )
    parser.add_argument(
        "--calibrate-only",
        action="store_true",
        help=(
            "Run calibration with plotting, save results (timestamped .npz), "
            "then exit with a reminder about --update-model."
        ),
    )
    parser.add_argument(
        "--viz-validation",
        action="store_true",
        help=(
            "Visually validate a previously exported modified URDF via "
            "viser.  Use --model to specify the file path; otherwise an "
            "interactive menu lists available modified URDFs."
        ),
    )
    parser.add_argument(
        "--model",
        type=str,
        default=None,
        help=(
            "Path to a modified URDF for --viz-validation.  Overrides "
            "interactive file selection."
        ),
    )
    parser.add_argument(
        "--interactive",
        action="store_true",
        help="Interactively select which steps to include (calibrate, export, "
        "verify, viz).",
    )
    parser.add_argument(
        "--no-plot",
        action="store_true",
        help="Suppress matplotlib plots during calibration (useful in CI).",
    )
    parser.add_argument(
        "--validation-data",
        type=str,
        default=None,
        help=(
            "Path to a separate validation measurement CSV. "
            "Overrides validation_data_file in config. "
            "Used by the quality report to compute FK improvement "
            "against ground truth."
        ),
    )
    parser.add_argument(
        "--html-report",
        action=argparse.BooleanOptionalAction,
        default=True,
        help=(
            "Export a self-contained HTML diagnostic report to the run directory "
            "after calibration. Use --no-html-report to skip."
        ),
    )
    parser.add_argument(
        "--geometric-calibration-yaml",
        action=argparse.BooleanOptionalAction,
        default=True,
        help=(
            "Export the PAL robot_state_publisher geometric_calibration "
            "deploy YAML (full + conservative/>=2sigma variants) to the "
            "run directory after calibration. Use "
            "--no-geometric-calibration-yaml to skip."
        ),
    )
    parser.add_argument(
        "--asset-id",
        type=str,
        default=None,
        help=(
            "Physical unit identifier for the report/verdict provenance "
            "record (e.g. 'TIAGO-42'). Overrides robot.instance.asset_id "
            "in the config; omit both to render as an unspecified unit."
        ),
    )
    parser.add_argument(
        "--operator",
        type=str,
        default=None,
        help="Operator name for the provenance record. Overrides "
        "robot.instance.operator in the config.",
    )
    parser.add_argument(
        "--archive",
        action=argparse.BooleanOptionalAction,
        default=True,
        help=(
            "Archive this run to results/runs/<asset>/calibration/"
            "<timestamp>/ (provenance, config snapshot, parameters, the "
            "HTML report / JSON verdict if generated, and reproduction.json) "
            "and append a summary line to results/runs/index.jsonl. Never "
            "overwrites a prior run. "
            "Use --no-archive to skip."
        ),
    )
    add_verification_args(parser)
    parser.add_argument(
        "--verify",
        action=argparse.BooleanOptionalAction,
        default=True,
        help=(
            "Write the scoped verdict (verdict.json) to the run directory; "
            "exit nonzero when required evidence fails or is not evaluated."
        ),
    )
    parser.add_argument(
        "--verbose",
        "-v",
        action="store_true",
        help="Enable verbose (INFO) logging.",
    )
    return parser.parse_args()


def _mocap_inputs(calib_config: dict) -> tuple[dict, dict]:
    """The held-out protocol manifest, and the protocol role of each data file.

    A file whose sha256 is not in the manifest has role ``None``: the run
    does not follow the protocol (examples#27).
    """
    import yaml

    protocol = describe_file(PROTOCOL)
    roles = {}
    if protocol["sha256"]:
        manifest = yaml.safe_load(Path(PROTOCOL).read_text())
        roles = {
            digest: (s["id"], s["role"])
            for s in manifest["sessions"]
            for digest in s["files"].values()
        }
    files = {}
    for key in ("data_file", "validation_data_file"):
        path = calib_config.get(key)
        if path:
            digest = describe_file(path)["sha256"]
            session, role = roles.get(digest, (None, None))
            files[key] = {"path": path, "session": session, "role": role}
    return {"protocol": protocol}, files


# ── Calibration ─────────────────────────────────────────────────────


def _run_calibration(
    urdf_path: str,
    config_path: str,
    *,
    plot: bool = True,
    verbose: bool = False,
    validation_data: str | None = None,
    html_report: bool = False,
    export: bool = False,
    output_path: str | None = None,
    geometric_calibration_yaml: bool = True,
    asset_id: str | None = None,
    operator: str | None = None,
    archive: bool = False,
    verify: bool = False,
    verification_scope: str = "execution",
    acceptance_profile=None,
) -> tuple[str | None, URDFComparison | None]:
    """Solve, optionally export, then finalize reports with the export stage."""
    tiago = load_robot(urdf_path, load_by_urdf=True, robot_pkg="tiago_description")
    tiago_calib = TiagoCalibration(tiago, config_path, del_list=[])
    tiago_calib.calib_config["known_baseframe"] = False
    tiago_calib.calib_config["known_tipframe"] = False
    if validation_data:
        tiago_calib.calib_config["validation_data_file"] = validation_data
    # CLI --asset-id/--operator override the config's robot.instance block
    # (if any) for this run's provenance record.
    if asset_id or operator:
        instance = dict(tiago_calib.calib_config.get("instance") or {})
        if asset_id:
            instance["asset_id"] = asset_id
        if operator:
            instance["operator"] = operator
        tiago_calib.calib_config["instance"] = instance
    tiago_calib.initialize()
    result = tiago_calib.solve(
        plotting=plot, enable_logging=verbose, html_report=False, report=True
    )
    param_names = tiago_calib.calib_config["param_name"]

    # Save with timestamp
    os.makedirs(DATA_DIR, exist_ok=True)
    ts = _timestamp_str()
    saved_path = os.path.join(DATA_DIR, f"calibration_results_{ts}.npz")
    # The URDF carries the joint corrections (the same values as the PAL
    # file); the base frame and marker point are the mocap setup and are
    # kept beside it (figaroh-plus#62, examples#28).
    corrections = tiago_calib.joint_corrections()
    frames = tiago_calib.metrology_frames()
    np.savez(
        saved_path,
        result=result.x,
        param_names=param_names,
        correction_names=list(corrections),
        correction_values=list(corrections.values()),
        frame_names=list(frames),
        frame_values=list(frames.values()),
    )
    print(f"Calibration results saved to {saved_path}")

    write_pal = export and geometric_calibration_yaml
    run_dir = None
    if html_report or write_pal or archive or verify:
        run_dir = compute_run_dir(tiago_calib)

    artifacts = {"results": describe_file(saved_path)} if archive else {}
    modified_urdf = comp = None
    export_failed = False
    if export:
        try:
            pal = None
            if write_pal:
                pal = run_dir / "master_calibration.yaml"
                export_geometric_calibration_yaml(
                    tiago_calib,
                    str(pal),
                    header_comment="TIAGo calibration -- full",
                    nominal_urdf=urdf_path,
                )
                export_geometric_calibration_yaml(
                    tiago_calib,
                    str(run_dir / "master_calibration_conservative.yaml"),
                    min_sigma=2.0,
                    header_comment="TIAGo calibration -- conservative (>=2sigma)",
                    nominal_urdf=urdf_path,
                )
                print(f"Geometric calibration YAML written to {run_dir}")
                if archive:
                    artifacts["pal"] = describe_file(pal)

            modified_urdf, comp, _ = export_with_verification(
                _export_params(saved_path),
                urdf_path,
                output_path=output_path,
                verbose=verbose,
            )
            if archive:
                artifacts["urdf"] = describe_file(modified_urdf)

            fidelity = verify_files(
                tiago_calib,
                nominal_urdf=urdf_path,
                exported_urdf=modified_urdf,
                pal_yaml=pal,
                configurations=tiago_calib.q_measured,
            )
            if fidelity is None:
                print("Export fidelity: NOT_EVALUATED (core verifier unavailable)")
            else:
                _print_fidelity(fidelity)
                export_failed = not fidelity.passed
        except Exception as exc:
            # Core records verification errors. Serialization can fail earlier.
            if not any(
                stage.stage == "export" and stage.status == "failed"
                for stage in tiago_calib.stages
            ):
                record_stage(tiago_calib, "export", "failed", str(exc))
            logger.exception("Calibration export failed")
            export_failed = True

    if html_report:
        tiago_calib.export_html_report(output_path=str(run_dir / "report.html"))

    verdict = None
    if verify:
        print("\n" + "=" * 60)
        print("VERIFICATION")
        print("=" * 60)
        verdict = run_verification(
            tiago_calib, run_dir, verification_scope, acceptance_profile
        )

    if archive:
        archive_run(tiago_calib, run_dir)
        inputs, data_roles = _mocap_inputs(tiago_calib.calib_config)
        write_reproduction_record(
            run_dir,
            processing={
                "known_baseframe": False,
                "known_tipframe": False,
                "del_list": [],
                "verification_scope": verification_scope if verify else None,
                "data_roles": data_roles,
            },
            inputs=inputs,
            artifacts=artifacts,
        )

    if run_dir:
        print(f"Results written to: {run_dir}")

    # Post-calibration residual summary -- read from evaluation_metrics
    # (already computed and printed in more detail by print_quality_report()
    # inside solve()) rather than recomputing independently, so there's a
    # single source of truth for "RMSE" instead of two numbers that used to
    # differ by sqrt(n_dofs) depending on which convention each computation
    # happened to use.
    metrics = tiago_calib.evaluation_metrics
    print("\nPost-calibration residual statistics (log map):")
    print(f"  Position RMSE: {metrics['rmse'] * 1000:.2f} mm")
    print(f"  Position MAE:  {metrics['mae'] * 1000:.2f} mm")

    if verdict is not None and not verdict.passed:
        print(f"\nVerification {verdict.status.upper()} ({verdict.scope}).")
        sys.exit(1)

    if export_failed:
        sys.exit(1)
    return modified_urdf, comp


def _print_fidelity(result):
    """Report calibrated-to-exported pose errors separately from correction size."""
    print(f"Export fidelity against calibrated FK ({result.n_samples} postures)")
    for name, errors in (("URDF", result.urdf), ("PAL YAML", result.pal)):
        if errors is not None:
            print(
                f"  {name} max position {errors.max_position:.3e} m, "
                f"max orientation {errors.max_orientation:.3e} rad"
            )
    print("Export fidelity:", "PASS" if result.passed else "FAIL")


# ── Export + verify ─────────────────────────────────────────────────


def _export_params(npz_path: str) -> dict:
    """Parameters to export from a saved results file.

    The joint corrections (``joint_corrections()``, the values the PAL file
    carries) plus the metrology frames, which ``export_urdf`` reports but
    does not write. Results saved before examples#28 hold only the fitted
    vector: one representative per dependent group, which reproduces the
    fit at the measured postures but differs from the PAL values.
    """
    data = np.load(npz_path)
    if "correction_names" in data:
        names = list(data["correction_names"]) + list(data["frame_names"])
        values = list(data["correction_values"]) + list(data["frame_values"])
        return dict(zip(names, values))
    print(
        "Note: results file predates joint_corrections(); exporting the "
        "fitted parameters as estimated."
    )
    return dict(zip(list(data["param_names"]), data["result"]))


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
        ts = _timestamp_str()
        output_path = str(nominal_path.parent / f"{stem}_modified_{ts}.urdf")

    if Path(output_path).resolve() == nominal_path.resolve() or (
        Path(output_path).exists() and Path(output_path).samefile(nominal_path)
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

    # Correction magnitude is independent of fidelity against the solved fit.
    print("Exported URDF vs nominal (size of the corrections)")
    print("=" * 60)
    comp = URDFComparison(str(nominal_path), modified_path)
    errors = comp.fk_consistency_check(n_samples=200)
    print(f"  Position RMSE:    {errors.rmse_position * 1000:.2f} mm")
    print(f"  Orientation RMSE: {errors.rmse_orientation * 180 / np.pi:.4f} deg")
    print(f"  Max position:     {errors.max_position * 1000:.2f} mm")
    print(f"  Max orientation:  {errors.max_orientation * 180 / np.pi:.4f} deg")
    print(f"  (samples: {len(errors.per_sample)})")

    return modified_path, comp, errors


# ── Visual validation ───────────────────────────────────────────────


def show_validation(comp: URDFComparison, *, force: bool = False):
    """Open interactive viser validation with trajectory, static comparison,
    error plots, replay, and opacity controls.

    The viser server ends in ``sleep_forever()``, so this never returns until
    the viewer is interrupted -- correct for someone looking at a browser, but
    it blocks any non-interactive caller (CI, a test subprocess, a piped run)
    until something kills it. Without a TTY the step is therefore skipped,
    unless *force* is set by an explicit ``--viz-validation`` request.

    Args:
        comp: The nominal-vs-modified URDF comparison to display.
        force: Open the viewer even without a TTY, for a caller that asked
            for visualisation specifically.

    See :meth:`URDFComparison.show_interactive_validation` for details.
    """
    if not force and not sys.stdin.isatty():
        print("  Non-interactive session; skipping visual validation.")
        print("  Run `python calibration.py --viz-validation` to open it.")
        return

    try:
        import viser  # noqa: F401
    except ImportError:
        print("  viser not installed; skipping visual validation.")
        return

    comp.show_interactive_validation(n_trajectory=50, port=8080)


# ── Mode handlers ───────────────────────────────────────────────────


def _run_update_model(args: argparse.Namespace) -> None:
    """Load saved .npz → export URDF → verify FK."""
    # Select .npz file
    npz_path = args.model if args.model else _select_npz()
    print(f"\nLoading calibration results from: {npz_path}")
    params = _export_params(npz_path)
    print(f"Loaded {len(params)} calibration parameters.")

    # Export + verify
    modified_urdf, comp, errors = export_with_verification(
        params,
        str(args.urdf),
        output_path=args.output,
        verbose=args.verbose,
    )

    print("Export fidelity: NOT_EVALUATED (saved NPZ lacks the solved model)")
    print("\n" + "=" * 60)
    print("Update complete.")
    print(f"  Source results: {npz_path}")
    print(f"  Nominal URDF:   {args.urdf}")
    print(f"  Modified URDF:  {modified_urdf}")
    print("=" * 60)


def _run_viz_validation(args: argparse.Namespace) -> None:
    """Visually validate a previously exported modified URDF."""
    # Select modified URDF
    if args.model:
        modified_path = args.model
    else:
        modified_path = _select_modified_urdf(URDF_STEM)
    print(f"\nValidating modified URDF: {modified_path}")
    print(f"  Against nominal: {args.urdf}")

    comp = URDFComparison(str(args.urdf), modified_path)
    # Explicit request: honour it even when stdout is piped.
    show_validation(comp, force=True)


# ── Main ────────────────────────────────────────────────────────────


def main() -> None:
    """Run the full calibration → export → verify → visualise pipeline."""
    args = parse_args()

    logging.basicConfig(
        level=logging.INFO if args.verbose else logging.WARNING,
        format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
    )

    # Validate input files
    urdf_path = Path(args.urdf)
    config_path = Path(args.config)
    if not urdf_path.exists():
        print(f"Error: URDF not found: {urdf_path}", file=sys.stderr)
        sys.exit(1)

    try:
        # ── MODE: --update-model ──
        if args.update_model:
            _run_update_model(args)
            return

        # ── MODE: --viz-validation ──
        if args.viz_validation:
            _run_viz_validation(args)
            return

        # Determine which steps to run
        if args.interactive:
            if not sys.stdin.isatty():
                print(
                    "Warning: --interactive with non-TTY stdin. "
                    "Running full pipeline."
                )
                steps = ["calibrate", "export", "verify", "viz"]
            else:
                steps = _select_steps()
        else:
            steps = ["calibrate", "export", "verify", "viz"]
            if args.calibrate_only:
                steps = ["calibrate"]

        # Auto-enable dependencies
        if "viz" in steps and "export" not in steps:
            print(
                "Note: 'viz' requires a modified URDF. Including 'export' + 'verify'."
            )
            steps.extend(["export", "verify"])

        # Validate config (needed by calibration step)
        if "calibrate" in steps and not config_path.exists():
            print(f"Error: Config not found: {config_path}", file=sys.stderr)
            sys.exit(1)

        modified_urdf = comp = None
        if "calibrate" in steps:
            modified_urdf, comp = _run_calibration(
                str(urdf_path),
                str(config_path),
                plot=not args.no_plot,
                verbose=args.verbose,
                validation_data=args.validation_data,
                html_report=args.html_report,
                export="export" in steps,
                output_path=args.output,
                geometric_calibration_yaml=args.geometric_calibration_yaml,
                asset_id=args.asset_id,
                operator=args.operator,
                archive=args.archive,
                verify=args.verify,
                verification_scope=args.verification_scope,
                acceptance_profile=args.acceptance_profile,
            )
            if args.calibrate_only:
                print(
                    "\nTip: Run `python calibration.py --update-model` "
                    "to export URDF and verify FK."
                )
                return
        elif "export" in steps:
            npz_path = _select_npz()
            print(f"Loading calibration results from: {npz_path}")
            modified_urdf, comp, _ = export_with_verification(
                _export_params(npz_path),
                str(urdf_path),
                output_path=args.output,
                verbose=args.verbose,
            )
            print("Export fidelity: NOT_EVALUATED (saved NPZ lacks the solved model)")

        # ── Phase 3: Visual validation ──
        if "viz" in steps and comp is not None:
            show_validation(comp)

        print("\n" + "=" * 60)
        if modified_urdf:
            print("Export complete.")
            print(f"  Nominal URDF:  {urdf_path}")
            print(f"  Modified URDF: {modified_urdf}")
        print("=" * 60)

    except Exception as e:
        print(f"\nError: {e}", file=sys.stderr)
        import traceback

        traceback.print_exc()
        sys.exit(1)


if __name__ == "__main__":
    main()
