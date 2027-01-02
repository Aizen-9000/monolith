#!/usr/bin/env python3
"""C9 observation/truth firewall tests.

Static import graph over client, estimators, and correction; runtime
observation walker; and sentinel test that changes truth records and checks
that the estimator-visible observation output is identical.
"""

import ast
import dataclasses
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

import sim.truth as truth_mod  # noqa: E402
from client.gantry import Gantry  # noqa: E402
from client.scan import ScanSpec  # noqa: E402

FAST_HOMING_PARAMS = (
    ("PULSE", 1),
    ("DIRSETUP", 1),
    ("DIRHOLD", 1),
    ("ACCEL", 100000),
    ("HOMESPEED", 1000),
    ("HOMEBACKOFF", 10),
)

FORBIDDEN_IMPORTS = ("sim.params", "sim.truth", "sim.model")
SCANNED_PACKAGES = ("client", "estimators", "correction")
BAD_NAME_RE = re.compile(
    r"(?i)(seed|truth|true_|(^|_)r_[xy]($|_)|noise)"
)


def eq(actual, expected, label=""):
    if actual != expected:
        raise AssertionError(
            f"{label}\n  expected: {expected!r}\n  actual:   {actual!r}"
        )


def _imported_modules(path: Path):
    tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                yield alias.name
        elif isinstance(node, ast.ImportFrom):
            module = node.module or ""
            for alias in node.names:
                if module == "sim" and alias.name in ("params", "truth", "model"):
                    yield f"sim.{alias.name}"
                elif module:
                    yield f"{module}.{alias.name}"
                    yield module
                else:
                    yield alias.name


def test_static_import_firewall():
    violations = []
    for package in SCANNED_PACKAGES:
        package_dir = ROOT / package
        if not package_dir.is_dir():
            raise AssertionError(f"missing package directory {package}/")
        for path in sorted(package_dir.rglob("*.py")):
            for imported in _imported_modules(path):
                if any(imported == banned or imported.startswith(banned + ".")
                       for banned in FORBIDDEN_IMPORTS):
                    violations.append(
                        f"{path.relative_to(ROOT)} imports {imported}"
                    )
    if violations:
        raise AssertionError("truth import firewall: " + "; ".join(violations))

    import client.scan as scan_module
    for name in ("params", "truth", "model"):
        if hasattr(scan_module, name):
            raise AssertionError(
                f"client.scan exposes module attribute {name!r}"
            )


def _tiny_scan_result():
    gantry = Gantry(trailing_wait=0.0)
    try:
        for axis in ("x", "y"):
            for name, value in FAST_HOMING_PARAMS:
                gantry.set(axis, name, value)
        return gantry.scan(ScanSpec(mode="unidirectional", n_x=1, n_y=1))
    finally:
        gantry.close()


def _walk_observation(obj, path, seen):
    if isinstance(obj, (str, bytes, int, float, bool, type(None))):
        return
    if isinstance(obj, type):
        return
    oid = id(obj)
    if oid in seen:
        return
    seen.add(oid)
    if isinstance(obj, dict):
        for key, value in obj.items():
            key_text = str(key)
            if BAD_NAME_RE.search(key_text):
                raise AssertionError(
                    f"forbidden observation key {key_text!r} at {path}"
                )
            _walk_observation(value, f"{path}.{key_text}", seen)
        return
    if isinstance(obj, (list, tuple, set, frozenset)):
        for index, value in enumerate(obj):
            _walk_observation(value, f"{path}[{index}]", seen)
        return
    if dataclasses.is_dataclass(obj):
        for field in dataclasses.fields(obj):
            if BAD_NAME_RE.search(field.name):
                raise AssertionError(
                    f"forbidden observation attribute {field.name!r} "
                    f"at {path}"
                )
            _walk_observation(getattr(obj, field.name),
                              f"{path}.{field.name}", seen)
        return
    if hasattr(obj, "__dict__"):
        for name, value in vars(obj).items():
            if name.startswith("__"):
                continue
            if BAD_NAME_RE.search(name):
                raise AssertionError(
                    f"forbidden observation attribute {name!r} at {path}"
                )
            _walk_observation(value, f"{path}.{name}", seen)


def test_observation_has_no_truth_names():
    result = _tiny_scan_result()
    eq("seed" in result.metadata, False, "result metadata has no seed")
    for sample in result.samples:
        eq("seed" in sample["metadata"], False, "sample metadata has no seed")
    _walk_observation(result, "result", set())


def test_truth_sentinel_observations_identical():
    baseline = _tiny_scan_result()
    original = truth_mod.sample_point

    def altered_truth(*args, **kwargs):
        observation, record = original(*args, **kwargs)
        altered = dict(record)
        for key in ("x_true_carriage", "y_true_carriage",
                    "x_true_sensor", "y_true_sensor", "clean_value",
                    "no_noise_reading"):
            altered[key] = altered[key] + 123.0
        altered["r_x"] = altered["r_x"] + 7.0
        altered["r_y"] = altered["r_y"] - 7.0
        altered["noise"] = altered["noise"] + 5.0
        return observation, altered

    truth_mod.sample_point = altered_truth
    try:
        changed = _tiny_scan_result()
    finally:
        truth_mod.sample_point = original

    eq(baseline.samples, changed.samples,
       "sentinel: observations identical after truth change")
    eq(baseline.metadata, changed.metadata,
       "sentinel: metadata identical after truth change")
    eq(baseline.status["x"].raw, changed.status["x"].raw,
       "sentinel: X status identical after truth change")
    eq(baseline.status["y"].raw, changed.status["y"].raw,
       "sentinel: Y status identical after truth change")
    if (truth_mod.score_scan(baseline.result_id).truth_records
            == truth_mod.score_scan(changed.result_id).truth_records):
        raise AssertionError("sentinel: truth records did not change")


TESTS = [
    test_static_import_firewall,
    test_observation_has_no_truth_names,
    test_truth_sentinel_observations_identical,
]


def main():
    failures = 0
    for test in TESTS:
        try:
            test()
        except Exception as exc:
            failures += 1
            print(f"FAIL {test.__name__}: {exc}")
        else:
            print(f"PASS {test.__name__}")
    print(f"SUMMARY {len(TESTS) - failures}/{len(TESTS)} passed")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
