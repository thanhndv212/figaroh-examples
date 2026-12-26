"""Every calibration/identification ``solve()`` chooses its output explicitly.

Core 2.0 turns the printed report, the console log and the plots off by
default (figaroh-plus#267). Until then an unset flag warns.
"""

import ast
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
# Keywords only the calibration and identification solve() take; the optimal
# design, optimiser and NumPy solve() calls use none of them.
CALIBRATION = {"enable_logging", "max_iterations"}
IDENTIFICATION = {"decimate", "decimation_factor", "wls"}
SHARED = {"plotting", "html_report", "report"}


def _solve_options(tree):
    """(line, option names) of each calibration/identification solve()."""
    for node in ast.walk(tree):
        if (
            isinstance(node, ast.Call)
            and isinstance(node.func, ast.Attribute)
            and node.func.attr == "solve"
        ):
            names = {k.arg for k in node.keywords if k.arg}
        elif (
            isinstance(node, ast.keyword)
            and node.arg == "solve_kwargs"
            and isinstance(node.value, ast.Dict)
        ):
            names = {k.value for k in node.value.keys if isinstance(k, ast.Constant)}
        else:
            continue
        if names & (CALIBRATION | IDENTIFICATION | SHARED):
            yield getattr(node, "lineno", 0), names


def _missing(names):
    required = {"report"}
    if names & IDENTIFICATION:
        required.add("plotting")
    else:
        required.add("enable_logging")
    return required - names


def test_solve_calls_set_the_changing_flags():
    found, problems = 0, []
    for folder in ("examples", "tests"):
        for path in sorted((ROOT / folder).rglob("*.py")):
            for line, names in _solve_options(ast.parse(path.read_text("utf-8"))):
                found += 1
                missing = _missing(names)
                if missing:
                    where = f"{path.relative_to(ROOT)}:{line}"
                    problems.append(f"{where} leaves {sorted(missing)} unset")
    assert found >= 30  # the scan still recognises the calls
    assert not problems, "\n".join(problems)


@pytest.mark.parametrize(
    "call, missing",
    [
        ("c.solve(plotting=False, enable_logging=False)", {"report"}),
        ("c.solve(max_iterations=3, report=True)", {"enable_logging"}),
        ("i.solve(decimate=True, report=False)", {"plotting"}),
        ("i.solve(decimate=True, plotting=False, report=False)", set()),
    ],
)
def test_the_scan_names_what_is_unset(call, missing):
    ((_, names),) = _solve_options(ast.parse(call))
    assert _missing(names) == missing
