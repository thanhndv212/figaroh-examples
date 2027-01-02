#!/usr/bin/env python3
"""
Validation script for figaroh-examples.

Runs the pytest suite and all available example scripts, then reports a
summary. Designed to be used as a post-phase quality gate after
implementation work.

Usage:
    python validate.py              # run tests + all scripts
    python validate.py --tests-only # run pytest only (tests marked slow skipped)
    python validate.py --full-tests # also run tests marked slow
    python validate.py --scripts-only  # run example scripts only
    python validate.py --robot ur10 # run tests + scripts for one robot
    python validate.py --quick      # skip slow scripts (optimal_config, optimal_trajectory)
    python validate.py --changed    # only what the diff against main can affect
    python validate.py --changed origin/main --dry-run  # print the selection only
    python validate.py --changed --slow-scripts  # also run slow scripts

--changed [BASE] diffs BASE...HEAD plus the working tree and untracked files,
selects robots, test files and golden cases from tests/impact.yaml, and runs
those (plus the cheap cross-robot checks). Shared code, core/environment files
and unmapped paths select the full suite. It combines with --quick,
--tests-only, --scripts-only and --full-tests; it excludes --robot.
With --changed, slow scripts (is_slow entries such as optimal_config and
optimal_trajectory) are skipped by default; add --slow-scripts to run them.
A full run (no --changed) keeps running every script unless --quick is given.

Exit code: 0 if all required checks complete successfully, 1 on failure or timeout.
"""

import argparse
import json
import os
import subprocess
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

# --- Configuration -------------------------------------------------------

REPO_ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(REPO_ROOT / "tests"))
import impact  # noqa: E402  (change-to-test selector, tests/impact.yaml)

# Single-threaded BLAS/OpenMP for every child, as in hosted CI. Threaded
# reductions change summation order from run to run, and the trajectory
# optimizers amplify those last-bit differences: with the same seed,
# tiago/optimal_trajectory.py gave different trajectories, and sometimes
# failed, under default threading (#56). These override the parent
# environment so a validation run is reproducible.
DETERMINISTIC_THREAD_ENV = {
    "OMP_NUM_THREADS": "1",
    "OPENBLAS_NUM_THREADS": "1",
    "MKL_NUM_THREADS": "1",
    "VECLIB_MAXIMUM_THREADS": "1",
}

# Example scripts to validate, grouped by robot.
# Each entry: (script_name, timeout_seconds, is_slow, [extra_args])
#   extra_args is an optional list of CLI flags to pass to the script.
EXAMPLE_SCRIPTS = {
    "ur10": [
        (
            "calibration.py",
            120,
            False,
            ["--calibrate-only", "--no-plot", "--html-report"],
        ),
        ("update_model.py", 120, False),
        ("identification.py", 120, False, ["--verify", "--html-report"]),
        ("identification_reference.py", 120, False, ["--case", "all"]),
        ("hand_eye_reference_run.py", 300, False, ["--no-plot"]),
        ("script_api.py", 120, False),
        ("payload.py", 120, False),
        ("optimal_config.py", 600, True),
        ("optimal_trajectory.py", 600, True),
    ],
    "tiago": [
        (
            "calibration.py",
            120,
            False,
            ["--calibrate-only", "--no-plot", "--html-report"],
        ),
        ("update_model.py", 120, False),
        ("identification.py", 120, False, ["--verify", "--html-report"]),
        ("identification_reference.py", 300, False, ["--case", "all"]),
        ("optimal_config.py", 120, False),
        ("mocap_hardware.py", 300, False, ["real", "--archive", "--no-plot"]),
        ("head_camera_study.py", 300, False, ["--archive", "--no-plot"]),
        ("backlash_study.py", 300, False, ["--archive", "--no-plot"]),
        ("wrist_load.py", 120, False),
        ("optimal_trajectory.py", 1200, True),
    ],
    "talos": [
        (
            "calibration_upperbody.py",
            120,
            False,
            ["--calibrate-only", "--no-plot", "--html-report"],
        ),
        ("update_model.py", 120, False),
        ("optimal_config.py", 300, False),
        ("mocap_reference_run.py", 300, False, ["--no-plot"]),
    ],
    "talos_table_contact": [
        ("reference_run.py", 300, False, ["--no-plot"]),
    ],
    "staubli_tx40": [
        ("identification.py", 120, False, ["--verify", "--html-report"]),
        ("optimal_config.py", 300, False),
        ("optimal_trajectory.py", 1200, True),
        ("update_model.py", 120, False),
    ],
    "so101": [
        ("identification.py", 120, False, ["--verify", "--html-report"]),
        ("update_model.py", 120, False),
    ],
}

# --- Helpers -------------------------------------------------------------


class Result:
    """Track pass/fail/skip/timeout for a single check."""

    def __init__(self, name, category):
        self.name = name
        self.category = category  # "test" or "script"
        self.status = "unknown"  # pass, fail, skip, timeout
        self.duration = 0.0
        self.output = ""
        self.error = ""

    def __repr__(self):
        icon = {
            "pass": "PASS",
            "fail": "FAIL",
            "skip": "SKIP",
            "timeout": "TIMEOUT",
            "unknown": "?",
        }[self.status]
        return f"[{icon}] {self.category}/{self.name} ({self.duration:.1f}s)"


def save_command_log(label, cmd, cwd, started, returncode, stdout, stderr, timed_out):
    """Preserve child output, exit status and timeout evidence."""
    directory = REPO_ROOT / "validation_logs"
    directory.mkdir(exist_ok=True)
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
    stem = f"{label.replace('/', '-')}-{stamp}"
    (directory / f"{stem}.stdout.log").write_text(stdout)
    (directory / f"{stem}.stderr.log").write_text(stderr)
    (directory / f"{stem}.json").write_text(
        json.dumps(
            {
                "command": cmd,
                "cwd": str(cwd),
                "returncode": returncode,
                "timed_out": timed_out,
                "elapsed_s": time.time() - started,
            },
            indent=2,
        )
    )
    print(f"  Full output: {directory / stem}")


def run_command(cmd, cwd, timeout, env_extra=None, label=None):
    """Run a command, return (returncode, stdout, stderr, timed_out).

    Full stdout/stderr and exit/timeout metadata are kept under
    ``validation_logs/<label>-<utc stamp>.*``; a timeout records no exit code.
    """
    label = label or f"{Path(cwd).name}-{Path(cmd[-1]).stem}"
    env = os.environ.copy()
    env.update(DETERMINISTIC_THREAD_ENV)
    if env_extra:
        env.update(env_extra)

    started = time.time()
    try:
        proc = subprocess.run(
            cmd,
            cwd=str(cwd),
            capture_output=True,
            text=True,
            timeout=timeout,
            env=env,
        )
        save_command_log(
            label, cmd, cwd, started, proc.returncode, proc.stdout, proc.stderr, False
        )
        return proc.returncode, proc.stdout, proc.stderr, False
    except subprocess.TimeoutExpired as e:
        out = e.stdout or ""
        err = e.stderr or ""
        if isinstance(out, bytes):
            out = out.decode("utf-8", errors="replace")
        if isinstance(err, bytes):
            err = err.decode("utf-8", errors="replace")
        save_command_log(label, cmd, cwd, started, None, out, err, True)
        return -1, out, err, True


def run_pytest(full=False, targets=None):
    """Run the pytest suite from repo root; skip tests marked slow unless ``full``.

    ``targets`` (test files and node ids) narrows the run; default is tests/.
    """
    print("\n" + "=" * 70)
    print("  PYTEST SUITE")
    print("=" * 70)

    result = Result("pytest", "test")
    start = time.time()

    # The suite runs ~3m40s: eight example scripts as subprocesses plus the
    # talos table-contact fixtures, which alone account for ~2 minutes of
    # setup. 180s used to be unreachable for a different reason -- three
    # calibration scripts each burned a full 120s timeout on the interactive
    # viser step -- so raising this only became meaningful once that was
    # fixed. Keep the headroom: a machine slower than this one still needs to
    # finish, and a genuine hang is caught by the per-script timeouts below.
    # Tests marked slow (script smoke runs, which the script checks below
    # repeat, and multi-draw robot fits) push the suite past this timeout;
    # they run only with --full-tests.
    cmd = [sys.executable, "-m", "pytest", *(targets or ["tests/"]), "-v", "--tb=short"]
    if not full:
        cmd += ["-m", "not slow"]
    rc, stdout, stderr, timed_out = run_command(
        cmd,
        cwd=REPO_ROOT,
        # golden outputs, held-out protocol and export checks rerun the
        # examples: ~10 min on a laptop (examples#28)
        timeout=1200,
        label="pytest",
    )

    result.duration = time.time() - start
    result.output = stdout
    result.error = stderr

    if timed_out:
        result.status = "timeout"
    elif rc == 0:
        result.status = "pass"
    else:
        result.status = "fail"

    # Print last meaningful line (summary)
    for line in stdout.splitlines():
        if "passed" in line or "failed" in line or "error" in line:
            print(f"  {line.strip()}")
            break

    if result.status != "pass":
        # Show failing tests
        for line in stdout.splitlines():
            if "FAILED" in line or "ERROR" in line:
                print(f"    {line.strip()}")

    print(f"  -> {result}")
    return result


def run_example_script(robot, script, timeout, is_slow, quick=False, extra_args=None):
    """Run a single example script from its robot directory."""
    if quick and is_slow:
        r = Result(f"{robot}/{script}", "script")
        r.status = "skip"
        r.output = "Skipped (slow script; --quick, or --changed without --slow-scripts)"
        print(f"  -> {r}")
        return r

    script_path = REPO_ROOT / "examples" / robot / script
    r = Result(f"{robot}/{script}", "script")

    if not script_path.exists():
        r.status = "skip"
        r.output = f"File not found: {script_path}"
        print(f"  -> {r}")
        return r

    print(f"\n  Running {robot}/{script} ...")
    start = time.time()

    cmd = [sys.executable, script]
    if extra_args:
        cmd.extend(extra_args)

    rc, stdout, stderr, timed_out = run_command(
        cmd,
        cwd=script_path.parent,
        timeout=timeout,
        env_extra={"MPLBACKEND": "Agg"},  # non-interactive matplotlib
        label=f"{robot}-{Path(script).stem}",
    )

    r.duration = time.time() - start
    r.output = stdout
    r.error = stderr

    if timed_out:
        r.status = "timeout"
    elif rc == 0:
        r.status = "pass"
    else:
        r.status = "fail"

    # Print last few meaningful lines
    lines = stdout.strip().splitlines()
    if lines:
        # Show last 3 lines of stdout
        for line in lines[-3:]:
            print(f"    {line.strip()}")

    if r.status == "fail" and stderr:
        # Show error traceback
        err_lines = stderr.strip().splitlines()
        for line in err_lines[-5:]:
            print(f"    [stderr] {line.strip()}")

    print(f"  -> {r}")
    return r


def run_all_scripts(robots=None, quick=False):
    """Run all (or filtered) example scripts."""
    print("\n" + "=" * 70)
    print("  EXAMPLE SCRIPTS")
    print("=" * 70)

    results = []
    target_robots = robots if robots is not None else list(EXAMPLE_SCRIPTS.keys())

    for robot in target_robots:
        if robot not in EXAMPLE_SCRIPTS:
            print(f"\n  Unknown robot: {robot}")
            continue

        print(f"\n  --- {robot} ---")
        for entry in EXAMPLE_SCRIPTS[robot]:
            if len(entry) == 4:
                script, timeout, is_slow, extra_args = entry
            else:
                script, timeout, is_slow = entry
                extra_args = []
            r = run_example_script(robot, script, timeout, is_slow, quick, extra_args)
            results.append(r)

    return results


def print_summary(test_results, script_results):
    """Print final summary table."""
    print("\n" + "=" * 70)
    print("  VALIDATION SUMMARY")
    print("=" * 70)

    all_results = test_results + script_results

    incomplete = not all_results or any(
        r.status not in {"pass", "fail", "skip", "timeout"} for r in all_results
    )
    counts = {"pass": 0, "fail": 0, "skip": 0, "timeout": 0}
    for r in all_results:
        counts[r.status] = counts.get(r.status, 0) + 1

    # Test results
    if test_results:
        print("\n  Tests:")
        for r in test_results:
            print(f"    {r}")

    # Script results
    if script_results:
        print("\n  Scripts:")
        for r in script_results:
            print(f"    {r}")

    # Totals
    print(
        f"\n  Total: {counts['pass']} passed, {counts['fail']} failed, "
        f"{counts['skip']} skipped, {counts['timeout']} timed out"
    )

    # Final verdict
    print("\n" + "-" * 70)
    if counts["fail"] > 0:
        print(f"  RESULT: FAIL ({counts['fail']} failure(s))")
    elif counts["timeout"] > 0 or incomplete:
        print(
            f"  RESULT: INCOMPLETE ({counts['timeout']} required timeout(s); empty or unknown evidence also prevents acceptance)"
        )
    elif counts["skip"] > 0:
        print(f"  RESULT: PASS ({counts['skip']} skipped check(s) not established)")
    else:
        print("  RESULT: ALL PASS")
    print("-" * 70)

    return counts["fail"] == 0 and counts["timeout"] == 0 and not incomplete


def git_lines(*args):
    proc = subprocess.run(
        ["git", *args], cwd=str(REPO_ROOT), capture_output=True, text=True
    )
    if proc.returncode != 0:
        raise RuntimeError(f"git {' '.join(args)} failed: {proc.stderr.strip()}")
    return [line for line in proc.stdout.splitlines() if line.strip()]


def changed_paths(base):
    """Paths changed in BASE...HEAD, the working tree and untracked files."""
    paths = set(git_lines("diff", "--name-only", f"{base}...HEAD"))
    paths.update(git_lines("diff", "--name-only", "HEAD"))
    paths.update(git_lines("ls-files", "--others", "--exclude-standard"))
    return sorted(paths)


def golden_node_ids(golden_ids):
    """test_golden_outputs node ids whose case contains one of ``golden_ids``."""
    if not golden_ids:
        return []
    sys.path.insert(0, str(REPO_ROOT / "tests" / "golden"))
    import golden_outputs

    return [
        f"tests/test_golden_outputs.py::test_example_outputs_match_reference[{case}]"
        for case in golden_outputs.CASES
        if any(g in case for g in golden_ids)
    ]


def print_selection(base, paths, sel):
    """Print the selection and its reasons; keep a copy in validation_logs/."""
    print("\n" + "=" * 70)
    print(f"  CHANGE-SCOPED SELECTION (base: {base}, {len(paths)} changed path(s))")
    print("=" * 70)
    if sel.full:
        print("  Scope:   FULL suite (all robots, all scripts)")
    else:
        print(f"  Robots:  {', '.join(sel.robots) or '(none)'}")
        print(f"  Tests:   {len(sel.test_files)} file(s)")
        for t in sel.test_files:
            print(f"    {t}")
        print(f"  Golden:  {', '.join(sel.golden_ids) or '(none)'}")
    print("  Reasons:")
    for reason in sel.reasons:
        print(f"    {reason}")
    directory = REPO_ROOT / "validation_logs"
    directory.mkdir(exist_ok=True)
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
    log = directory / f"changed-selection-{stamp}.json"
    log.write_text(
        json.dumps({"base": base, "changed_paths": paths, **sel.to_dict()}, indent=2)
    )
    print(f"  Selection log: {log}")


# --- Main ----------------------------------------------------------------


def main():
    parser = argparse.ArgumentParser(
        description="Validate figaroh-examples: run tests and example scripts."
    )
    parser.add_argument(
        "--tests-only",
        action="store_true",
        help="Run pytest only, skip example scripts.",
    )
    parser.add_argument(
        "--scripts-only",
        action="store_true",
        help="Run example scripts only, skip pytest.",
    )
    parser.add_argument(
        "--robot",
        type=str,
        default=None,
        help="Run scripts for a single robot (ur10, tiago, talos, staubli_tx40, so101).",
    )
    parser.add_argument(
        "--quick",
        action="store_true",
        help="Skip slow scripts (optimal_config, optimal_trajectory).",
    )
    parser.add_argument(
        "--full-tests",
        action="store_true",
        help="Also run tests marked slow (skipped by default).",
    )
    parser.add_argument(
        "--slow-scripts",
        action="store_true",
        help="With --changed: also run slow scripts (skipped by default).",
    )
    parser.add_argument(
        "--changed",
        nargs="?",
        const="main",
        default=None,
        metavar="BASE",
        help="Run only what the diff against BASE (default main) can affect.",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="With --changed: print the selection and exit without running.",
    )
    args = parser.parse_args()
    if args.changed is not None and args.robot:
        parser.error("--changed and --robot are mutually exclusive")
    if args.dry_run and args.changed is None:
        parser.error("--dry-run requires --changed")
    if args.slow_scripts and args.changed is None:
        parser.error("--slow-scripts requires --changed")

    print("=" * 70)
    print("  figaroh-examples Validation")
    print(f"  Python: {sys.executable}")
    print(f"  Repo:   {REPO_ROOT}")
    print("=" * 70)

    test_results = []
    script_results = []
    targets = None
    robots = [args.robot] if args.robot else None

    if args.changed is not None:
        try:
            paths = changed_paths(args.changed)
        except RuntimeError as exc:
            parser.error(str(exc))
        sel = impact.select(paths)
        print_selection(args.changed, paths, sel)
        if args.dry_run:
            sys.exit(0)
        if not sel.full:
            targets = sel.test_files + golden_node_ids(sel.golden_ids)
            robots = impact.script_keys(sel.robots)

    if not args.scripts_only:
        test_results.append(run_pytest(full=args.full_tests, targets=targets))

    if not args.tests_only:
        # --changed skips slow scripts unless --slow-scripts (#141)
        skip_slow = args.quick or (args.changed is not None and not args.slow_scripts)
        script_results = run_all_scripts(robots=robots, quick=skip_slow)

    success = print_summary(test_results, script_results)
    sys.exit(0 if success else 1)


if __name__ == "__main__":
    main()
