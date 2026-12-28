"""The benchmark harness: what a measure records, the host record, and the gate's rules."""

from __future__ import annotations

import sys
import types

import numpy as np
import pytest

from benchmarks import gate, harness

# Measure


def test_values_compare_bit_for_bit_nan_included():
    a = harness.numbers_of({"x": np.array([1.0, np.nan]), "J": np.float64(2.0)})

    assert a["J"] == 2.0 and a["x"][0] == 1.0 and np.isnan(a["x"][1])
    assert harness.same_bits(a, harness.numbers_of({"x": [1.0, np.nan], "J": 2.0}))
    assert not harness.same_bits(
        a, harness.numbers_of({"x": [1.0, np.nan], "J": 2.0 + 1e-16 * 4})
    )


def test_a_scenario_runs_from_the_runner_with_its_values_and_timings(monkeypatch):
    module = types.ModuleType("benchmarks.scenarios.fake")

    def scenario(size="full"):
        harness.measure(lambda: {"tiny": 1.0, "full": 2.0}[size], lambda r: {"y": r})
        return {"extra": 3.0}

    module.scenario = scenario
    monkeypatch.setitem(sys.modules, "benchmarks.scenarios.fake", module)

    record = harness.run_scenario("fake", "tiny")

    assert record["scenario"] == "fake"
    assert record["values"] == {"y": 1.0, "extra": 3.0}
    assert set(record["timings"]) == {"run"}
    with pytest.raises(ValueError, match="size"):
        harness.run_scenario("fake", "huge")


def test_a_scenario_in_its_own_process_imports_the_library_it_is_given(tmp_path):
    # A library whose import fails with its own message: the error names it only when
    # the process imported it, not this checkout's minilink
    fake = tmp_path / "library" / "minilink"
    fake.mkdir(parents=True)
    (fake / "__init__.py").write_text('raise ImportError("the fake library")\n')

    record = harness.run_in_process(
        "ppo_drone", "tiny", library_root=tmp_path / "library", timeout=120
    )

    assert "the fake library" in record["error"]


# The host record


# The gate


def record_of(values, timings=None):
    timings = timings or {"run": {"cold_s": 1.0, "warm_s": 0.5, "repeats_equal": True}}
    return {"scenario": "fake", "size": "tiny", "timings": timings, "values": values}


@pytest.fixture
def committed(monkeypatch):
    """A committed reference for the fake scenario, and no baseline for any host."""
    reference = {
        "fake": {
            "tiny": {
                "values": {"J": 10.0, "x": [1.0, 2.0]},
            }
        }
    }
    monkeypatch.setattr(gate, "load_values", lambda: reference)
    monkeypatch.setattr(gate, "tolerance_of", lambda name: {"x": (0.0, 0.1)})
    monkeypatch.setattr(gate, "long_run_of", lambda name: ("x",))
    monkeypatch.setattr(gate, "load_baseline", lambda host_id: None)


def statuses(verdicts):
    return {number: status for number, status, _ in verdicts}


def test_accuracy_passes_within_its_tolerance_and_fails_outside(committed):
    passing = gate.judge(
        record_of({"J": 10.0 + 1e-6, "x": [1.05, 2.0], "new": 1.0}), "h"
    )
    failing = gate.judge(record_of({"J": 10.1, "x": [1.2, 2.0]}), "h")

    # x is a long run and "h" has no baseline: printed against the committed, not gated
    assert statuses(passing) == {"J": "pass", "x": "info", "new": "new"}
    assert statuses(failing) == {"J": "fail", "x": "info"}


def test_against_a_base_a_long_run_value_is_checked_against_the_base_run_beside_it(
    committed,
):
    base = {"J": 10.0, "x": [7.0, 8.0]}

    same = gate.judge(record_of({"J": 10.0, "x": [7.0, 8.0]}), "h", base)
    moved = gate.judge(record_of({"J": 10.0, "x": [1.0, 2.0]}), "h", base)

    assert statuses(same) == {"J": "pass", "x": "pass"}
    assert statuses(moved) == {"J": "pass", "x": "fail"}


def test_a_committed_value_missing_from_the_run_fails(committed):
    verdicts = gate.judge(record_of({"x": [1.0, 2.0]}), "h")

    assert statuses(verdicts)["J"] == "fail"


def test_the_jax_ratio_fails_only_when_it_collapses(monkeypatch, committed):
    reference = {"fake": {"tiny": {"values": {}, "ratios": {"jax_over_numpy": 9.0}}}}
    monkeypatch.setattr(gate, "load_values", lambda: reference)

    def timings(jax_warm_s):
        return {
            "numpy": {"cold_s": 1.0, "warm_s": 1.0, "repeats_equal": True},
            "jax": {"cold_s": 1.0, "warm_s": jax_warm_s, "repeats_equal": True},
        }

    assert statuses(gate.judge(record_of({}, timings(0.2)), "h")) == {
        "jax_over_numpy": "pass"
    }
    assert statuses(gate.judge(record_of({}, timings(0.5)), "h")) == {
        "jax_over_numpy": "fail"
    }


def test_against_the_base_the_fastest_rounds_compare_above_the_floor():
    verdicts = gate.judge_against(
        {"solve": [0.9, 0.7], "tiny": [0.01], "new": [1.0]},
        {"solve": [0.5, 0.6], "tiny": [0.001]},
        factor=1.5,
    )

    assert statuses(verdicts) == {"solve": "pass", "tiny": "info", "new": "new"}
    assert statuses(gate.judge_against({"solve": [0.8]}, {"solve": [0.5]}, 1.5)) == {
        "solve": "fail"
    }
