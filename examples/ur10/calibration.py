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
UR10 calibration, URDF update, and validation — all-in-one entry-point.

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
import re
import sys
from pathlib import Path

import numpy as np

# Add project root to path for imports (prefer `pip install -e .` instead)
project_root = Path(__file__).parents[2]
if str(project_root) not in sys.path:
    sys.path.insert(0, str(project_root))

from examples.ur10.utils.ur10_tools import UR10Calibration  # noqa: E402
from figaroh.tools.robot import load_robot  # noqa: E402
from figaroh.tools.export_validation import URDFComparison  # noqa: E402
from examples.calibration_export import (  # noqa: E402
    export_with_verification,
    finish_calibration,
    saved_parameters,
)

DATA_DIR = "data/calibration"
URDF_STEM = "ur10_robot"  # stem for discovering modified URDFs
NOMINAL_URDF = "urdf/ur10_robot.urdf"
# The bundled URDF has the dimensions of a UR10e, not of a UR10.
NOMINAL_KINEMATICS = "../../models/ur_description/config/ur10e/default_kinematics.yaml"


# ── Timestamp and file discovery helpers ────────────────────────────


def _timestamp_str() -> str:
    """Return a compact timestamp string for filenames (YYYYMMDD_HHMMSS)."""
    return datetime.datetime.now().strftime("%Y%m%d_%H%M%S")


def _discover_npz_files(data_dir: str = DATA_DIR) -> list[Path]:
    """Return sorted list of calibration .npz files, newest last."""
    files = sorted(Path(data_dir).glob("calibration_results_*.npz"))
    if not files:
        files = sorted(Path("data").glob("calibration_results_*.npz"))
    if not files:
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
        return str(files[-1])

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
        return [s[0] for s in steps_info]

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
            "UR10 calibration, URDF update, and validation — all-in-one entry-point. "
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
        default="config/ur10_unified_config.yaml",
        help="Path to unified config YAML file (default: %(default)s)",
    )
    parser.add_argument(
        "--urdf",
        type=str,
        default=NOMINAL_URDF,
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
            "Overrides validation_data_file in config."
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
    ur_file = parser.add_mutually_exclusive_group()
    ur_file.add_argument(
        "--ur-kinematics",
        type=str,
        default=None,
        metavar="PATH",
        help=(
            "Kinematics file --urdf was generated from: the one extracted "
            "from your robot, or the UR description's default. The calibrated "
            "one is written to the run directory as ur_kinematics.yaml "
            "(requires figaroh >= 1.5). Default: the UR10e default file for "
            "the bundled URDF, no file for another --urdf."
        ),
    )
    ur_file.add_argument(
        "--no-ur-kinematics",
        action="store_true",
        help="Don't write the calibrated UR kinematics file.",
    )
    parser.add_argument(
        "--asset-id",
        type=str,
        default=None,
        help=(
            "Physical unit identifier for the report/verdict provenance "
            "record (e.g. 'UR10-007'). Overrides robot.instance.asset_id "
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
            "<timestamp>/ (provenance, config snapshot, parameters, and "
            "the HTML report if generated) and append a summary line to "
            "results/runs/index.jsonl. Never overwrites a prior run. "
            "Use --no-archive to skip."
        ),
    )
    parser.add_argument(
        "--verbose",
        "-v",
        action="store_true",
        help="Enable verbose (INFO) logging.",
    )
    args = parser.parse_args()
    bundled = Path(args.urdf).resolve() == Path(NOMINAL_URDF).resolve()
    if args.ur_kinematics is None and bundled and not args.no_ur_kinematics:
        args.ur_kinematics = NOMINAL_KINEMATICS
    return args


# ── Calibration ─────────────────────────────────────────────────────


def _run_calibration(
    urdf_path: str,
    config_path: str,
    *,
    plot: bool = True,
    verbose: bool = False,
    validation_data: str | None = None,
    html_report: bool = False,
    geometric_calibration_yaml: bool = True,
    asset_id: str | None = None,
    operator: str | None = None,
    archive: bool = False,
    export: bool = False,
    output_path: str | None = None,
    ur_kinematics: str | None = None,
) -> tuple[str | None, URDFComparison | None]:
    """Solve and finish any requested export before archiving the run."""
    ur10 = load_robot(urdf_path, package_dirs="../../models", load_by_urdf=True)
    ur10_calib = UR10Calibration(ur10, config_path)
    ur10_calib.calib_config["known_baseframe"] = False
    ur10_calib.calib_config["known_tipframe"] = False
    if validation_data:
        ur10_calib.calib_config["validation_data_file"] = validation_data
    # CLI --asset-id/--operator override the config's robot.instance block
    # (if any) for this run's provenance record.
    if asset_id or operator:
        instance = dict(ur10_calib.calib_config.get("instance") or {})
        if asset_id:
            instance["asset_id"] = asset_id
        if operator:
            instance["operator"] = operator
        ur10_calib.calib_config["instance"] = instance
    ur10_calib.initialize()
    ur10_calib.solve(
        plotting=plot, enable_logging=verbose, html_report=False, report=True
    )
    # Post-calibration residual summary -- read from evaluation_metrics
    # (already computed and printed in more detail by print_quality_report()
    # inside solve()) rather than recomputing independently, so there's a
    # single source of truth for "RMSE" instead of several numbers that
    # used to differ depending on which convention each computation
    # happened to use.
    metrics = ur10_calib.evaluation_metrics
    overall = metrics["per_dof_stats"]["overall"]
    print("\nPost-calibration residual statistics (log map):")
    print(f"  Position RMSE:    {overall['pos_rmse_mm']:.2f} mm")
    print(f"  Orientation RMSE: {overall['orient_rmse_deg']:.4f} deg")
    print(f"  Position MAE:     {overall['pos_mae_mm']:.2f} mm")
    print(f"  Orientation MAE:  {overall['orient_mae_deg']:.4f} deg")
    # Combined 6-DOF aggregate -- mixes position (m) and orientation (rad)
    # into one norm, unlike the position-only/orientation-only figures
    # above; kept for backward compatibility with saved .npz comparisons.
    print(f"  Overall RMSE:     {metrics['rmse']:.6f}")
    print(f"  Overall MAE:      {metrics['mae']:.6f}")

    return finish_calibration(
        ur10_calib,
        urdf_path,
        robot="UR10",
        saved_path=Path(DATA_DIR) / f"calibration_results_{_timestamp_str()}.npz",
        export=export,
        output_path=output_path,
        write_pal=geometric_calibration_yaml,
        html_report=html_report,
        archive=archive,
        verbose=verbose,
        ur_kinematics=ur_kinematics,
    )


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
    npz_path = args.model if args.model else _select_npz()
    print(f"\nLoading calibration results from: {npz_path}")
    params = saved_parameters(npz_path)
    print(f"Loaded {len(params)} calibration parameters.")

    modified_urdf, comp, errors = export_with_verification(
        params,
        str(args.urdf),
        output_path=args.output,
        verbose=args.verbose,
    )

    print("\n" + "=" * 60)
    print("Update complete.")
    print(f"  Source results: {npz_path}")
    print(f"  Nominal URDF:   {args.urdf}")
    print(f"  Modified URDF:  {modified_urdf}")
    print("=" * 60)


def _run_viz_validation(args: argparse.Namespace) -> None:
    """Visually validate a previously exported modified URDF."""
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

        # ── Phase 1: Calibration ──
        modified_urdf = comp = None
        if "calibrate" in steps:
            modified_urdf, comp = _run_calibration(
                str(urdf_path),
                str(config_path),
                plot=not args.no_plot,
                verbose=args.verbose,
                validation_data=args.validation_data,
                html_report=args.html_report,
                geometric_calibration_yaml=args.geometric_calibration_yaml,
                asset_id=args.asset_id,
                operator=args.operator,
                archive=args.archive,
                export="export" in steps,
                output_path=args.output,
                ur_kinematics=args.ur_kinematics,
            )
            if args.calibrate_only:
                print(
                    "\nTip: Run `python calibration.py --update-model` "
                    "to export URDF and compare it with nominal FK."
                )
                return
        elif "export" in steps:
            modified_urdf, comp, _ = export_with_verification(
                saved_parameters(_select_npz()),
                str(urdf_path),
                output_path=args.output,
                verbose=args.verbose,
            )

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
