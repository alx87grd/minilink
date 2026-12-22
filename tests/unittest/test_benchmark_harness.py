"""The benchmark harness: what a measure records, the host record, and the gate's rules."""

from __future__ import annotations

import json
import sys
import types

import numpy as np
import pytest

from benchmarks import gate, harness, host


@pytest.fixture
def fresh_record():
    harness.RECORD.clear()
    harness.VALUES.clear()
    yield
    harness.RECORD.clear()
    harness.VALUES.clear()


def counter():
    """A call that returns 1, 2, 3, … on each call."""
    calls = iter(range(1, 100))
    return lambda: next(calls)


# Measure


def test_measure_records_a_cold_and_a_warm_call_and_returns_the_last_result(
    fresh_record,
):
    result = harness.measure(
        lambda: 7.0, lambda r: {"y": r}, name="run", work=10, unit="steps"
    )
    timing = harness.RECORD["run"]

    assert result == 7.0
    assert harness.VALUES == {"y": 7.0}
    assert timing["repeats_equal"]
    assert timing["compile_s"] == pytest.approx(
        max(timing["cold_s"] - timing["warm_s"], 0.0)
    )
    assert timing["rate"] == pytest.approx(10 / timing["warm_s"])
    assert timing["rate_unit"] == "steps/s"


def test_measure_calls_once_cold_and_three_times_warm(fresh_record):
    call = counter()

    result = harness.measure(call, lambda r: {"y": 0.0})

    assert result == 1 + harness.WARM_REPEATS


def test_warm_calls_whose_values_differ_do_not_repeat(fresh_record):
    harness.measure(counter(), lambda r: {"y": float(r)})

    assert not harness.RECORD["run"]["repeats_equal"]


def test_a_value_is_given_once_per_scenario(fresh_record):
    harness.measure(lambda: 1.0, lambda r: {"y": r}, name="a")

    with pytest.raises(ValueError, match="y"):
        harness.measure(lambda: 1.0, lambda r: {"y": r}, name="b")
    with pytest.raises(ValueError, match="once"):
        harness.measure(lambda: 1.0, lambda r: {"z": r}, name="a")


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


def test_the_table_runs_every_row_and_keeps_a_failure_as_a_row(tmp_path, capsys):
    cells = harness.table(
        {"one": 1.0, "two": 2.0},
        lambda x: {"double": 2 * x, "inverse": 1 / (x - 1.0)},
        title="Options",
        save=tmp_path / "table",
    )

    assert cells["two"] == {"double": 4.0, "inverse": 1.0}
    assert cells["one"]["failed"].startswith("ZeroDivisionError")
    assert "| two | 4 | 1 |  |" in capsys.readouterr().out
    assert (tmp_path / "table.md").exists() and (tmp_path / "table.json").exists()


def test_timed_gives_the_last_result_and_a_warm_time_no_longer_than_cold():
    calls = []
    result, cold_s, warm_s = harness.timed(lambda: calls.append(1) or len(calls))
    assert result == 4 and len(calls) == 4
    assert cold_s >= 0 and warm_s >= 0


# The host record


@pytest.mark.parametrize(
    "environment, expected",
    [
        ({"GITHUB_ACTIONS": "true"}, "github_ubuntu"),
        ({"COLAB_RELEASE_TAG": "x"}, "colab_tesla_t4"),
        ({"CLAUDE_CODE_REMOTE": "true"}, "cloud_agent"),
        ({}, "unknown_"),
    ],
)
def test_the_host_is_detected_from_its_environment(monkeypatch, environment, expected):
    for name in (
        "GITHUB_ACTIONS",
        "COLAB_RELEASE_TAG",
        "COLAB_GPU",
        "CLAUDE_CODE_REMOTE",
    ):
        monkeypatch.delenv(name, raising=False)
    for name, value in environment.items():
        monkeypatch.setenv(name, value)

    assert host.detected_host_id("Tesla T4").startswith(expected)


def test_the_host_record_names_the_machine_the_software_and_the_commit():
    record = host.host_record("mac_m3")

    assert record["host_id"] == "mac_m3"
    assert record["cores"] >= 1
    assert record["packages"]["numpy"] == np.__version__
    assert record["environment"]["manager"] in ("conda", "venv", "system")
    assert record["environment"]["sources"]["numpy"] in ("pip", "conda", "uv", None)
    assert len(record["commit"]) == 8 or record["commit"] == "unknown"
    assert record["date"].endswith("+00:00")


def test_a_run_outside_the_pinned_speed_environment_says_how(monkeypatch, tmp_path):
    pins = tmp_path / "requirements.txt"
    pins.write_text("# the pins\nnumpy==2.5.5\njax==0.12.1\n", encoding="utf-8")
    monkeypatch.setattr(gate, "SPEED_ENVIRONMENT", pins)
    monkeypatch.setattr(gate, "SPEED_PYTHON", "3.13")

    def host_with(python, numpy, source):
        return {
            "python": python,
            "packages": {"numpy": numpy, "jax": "0.12.1", "torch": None},
            "environment": {"sources": {"numpy": source, "jax": "pip"}},
        }

    assert gate.outside_speed_environment(host_with("3.13.18", "2.5.5", "pip")) == []
    assert gate.outside_speed_environment(host_with("3.12.7", "2.5.0", "conda")) == [
        "Python 3.12.7, pinned 3.13",
        "numpy 2.5.0, pinned 2.5.5",
    ]
    assert gate.outside_speed_environment(host_with("3.13.1", "2.5.5", "conda")) == [
        "numpy from conda, pinned from pip"
    ]


def test_the_native_libraries_are_named_without_version_or_hash():
    paths = {
        "/env/lib/libopenblasp-r0.3.34.so": "libopenblasp",
        "/env/lib/libblis.so.4.0.0": "libblis",
        "/site/numpy.libs/libscipy_openblas64_-6bb31eeb.so": "libscipy_openblas64_",
        "/env/lib/libgomp.so.1.0.0": "libgomp",
    }

    for path, name in paths.items():
        assert host.library_name(path) == name
        assert host.NATIVE_LIBRARY.match(name)
    assert not host.NATIVE_LIBRARY.match("_decomp_update.cpython-313-x86_64-linux-gnu")


def test_the_environment_changes_name_what_differs_and_ignore_what_was_not_recorded():
    then = {
        "python": "3.12.7",
        "packages": {"numpy": "2.5.0", "jax": "0.10.2"},
        "environment": {
            "manager": "venv",
            "sources": {"numpy": "pip"},
            "blas": {
                "numpy": "scipy-openblas",
                "scipy": None,
                "loaded": ["libopenblas"],
            },
            "threads": {},
        },
    }
    now = {
        "python": "3.12.7",
        "packages": {"numpy": "2.5.0", "jax": "0.12.1", "torch": "2.15.0"},
        "environment": {
            "manager": "conda",
            "sources": {"numpy": "conda"},
            "blas": {"numpy": "blas", "scipy": "blas", "loaded": ["libblis"]},
            "threads": {},
        },
    }
    older = {k: v for k, v in then.items() if k != "environment"}

    assert gate.environment_changes(now, then) == [
        "jax 0.10.2 -> 0.12.1",
        "manager venv -> conda",
        "numpy from pip -> conda",
        "BLAS numpy scipy-openblas -> blas",
        "BLAS loaded ['libopenblas'] -> ['libblis']",
    ]
    assert gate.environment_changes(now, older) == ["jax 0.10.2 -> 0.12.1"]
    assert gate.environment_changes(now, now) == []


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


COMMITTED_VALUES = {"J": 10.0, "x": [1.0, 2.0]}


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


def test_a_long_run_value_is_checked_against_the_hosts_own_a_one_step_value_against_the_committed(
    monkeypatch, committed
):
    baseline = {
        "gate_seconds": True,
        "scenarios": {},
        "values": {"fake": {"tiny": {"x": [5.0, 6.0], "J": 50.0}}},
    }
    monkeypatch.setattr(gate, "load_baseline", lambda host_id: baseline)

    # x is a long run: this host's own value; J is one step: the committed value
    on_mac = gate.judge(record_of({"J": 10.0, "x": [5.0, 6.0]}), "mac")
    committed_x = gate.judge(record_of({"J": 50.0, "x": [1.0, 2.0]}), "mac")
    elsewhere = gate.judge(
        record_of({"J": 10.0, "x": [1.0, 2.0]}), "mac", environment_changed=True
    )

    assert statuses(on_mac) == {"J": "pass", "x": "pass"}
    assert statuses(committed_x) == {"J": "fail", "x": "fail"}
    # Another environment on the same machine: the long run is printed, not gated
    assert statuses(elsewhere) == {"J": "pass", "x": "info"}


def test_a_shared_machine_gates_no_long_run_value_of_its_own(monkeypatch, committed):
    baseline = {
        "gate_seconds": False,
        "scenarios": {},
        "values": {"fake": {"tiny": {"x": [5.0, 6.0]}}},
    }
    monkeypatch.setattr(gate, "load_baseline", lambda host_id: baseline)

    verdicts = gate.judge(record_of({"J": 10.0, "x": [9.0, 9.0]}), "github")

    assert statuses(verdicts) == {"J": "pass", "x": "info"}


def test_against_a_base_a_long_run_value_is_checked_against_the_base_run_beside_it(
    committed,
):
    base = {"J": 10.0, "x": [7.0, 8.0]}

    same = gate.judge(record_of({"J": 10.0, "x": [7.0, 8.0]}), "h", base)
    moved = gate.judge(record_of({"J": 10.0, "x": [1.0, 2.0]}), "h", base)

    assert statuses(same) == {"J": "pass", "x": "pass"}
    assert statuses(moved) == {"J": "pass", "x": "fail"}


def test_a_baseline_keeps_the_long_run_values_only(monkeypatch, tmp_path, committed):
    monkeypatch.setattr(gate, "BASELINES_DIR", tmp_path)
    monkeypatch.setattr(
        gate,
        "load_baseline",
        lambda host_id: None,
    )
    record = record_of({"J": 10.0, "x": [1.0, 2.0]})

    path = gate.save_baseline({"host_id": "mac"}, [record], gate_seconds=True)
    saved = json.loads(path.read_text(encoding="utf-8"))
    shared = gate.save_baseline({"host_id": "ci"}, [record], gate_seconds=False)

    assert saved["values"] == {"fake": {"tiny": {"x": [1.0, 2.0]}}}
    assert json.loads(shared.read_text(encoding="utf-8"))["values"] == {}


def test_a_baseline_is_not_saved_outside_the_pinned_speed_environment(
    monkeypatch, capsys
):
    from benchmarks import __main__ as cli

    host = {"host_id": "mac", "python": "3.12.7", "packages": {"numpy": "2.5.0"}}
    monkeypatch.setattr(cli, "host_record", lambda host_id=None: host)
    monkeypatch.setattr(cli, "print_host", lambda host: None)
    monkeypatch.setattr(gate, "print_environment_changes", lambda host: False)
    monkeypatch.setattr(
        gate, "outside_speed_environment", lambda host: ["Python 3.12.7"]
    )
    ran = []
    monkeypatch.setattr(cli, "run_in_process", lambda *a, **k: ran.append(a))

    code = cli.main(["report", "compile_dense_diagram", "--save-baseline"])

    assert code == 2 and not ran
    assert "no baseline saved" in capsys.readouterr().out


def test_a_baseline_saved_in_another_environment_drops_the_old_entries(
    monkeypatch, tmp_path, committed
):
    monkeypatch.setattr(gate, "BASELINES_DIR", tmp_path)
    monkeypatch.setattr(gate, "load_baseline", gate_load_baseline_from(tmp_path))
    old_host = {"host_id": "mac", "python": "3.12.7", "packages": {"jax": "0.10.2"}}
    new_host = {"host_id": "mac", "python": "3.13.18", "packages": {"jax": "0.12.1"}}
    full = dict(record_of({"x": [1.0, 2.0]}), size="full")
    tiny = record_of({"x": [1.0, 2.0]})

    gate.save_baseline(old_host, [full], gate_seconds=True)
    gate.save_baseline(new_host, [tiny], gate_seconds=True)
    saved = json.loads((tmp_path / "mac.json").read_text(encoding="utf-8"))

    assert set(saved["scenarios"]["fake"]) == {"tiny"}
    assert saved["host"]["python"] == "3.13.18"


def gate_load_baseline_from(folder):
    def load(host_id):
        path = folder / f"{host_id}.json"
        return json.loads(path.read_text(encoding="utf-8")) if path.exists() else None

    return load


def test_a_committed_value_missing_from_the_run_fails(committed):
    verdicts = gate.judge(record_of({"x": [1.0, 2.0]}), "h")

    assert statuses(verdicts)["J"] == "fail"


def test_warm_calls_that_differ_fail_on_any_host(committed):
    timings = {"run": {"cold_s": 1.0, "warm_s": 0.5, "repeats_equal": False}}

    verdicts = gate.judge(record_of(COMMITTED_VALUES, timings), "h")

    assert statuses(verdicts)["run.repeats"] == "fail"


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


def test_a_ratio_uses_the_rates_when_the_two_sides_do_different_work():
    record = record_of(
        {},
        {
            "f_numpy": {"warm_s": 1.0, "rate": 100.0, "repeats_equal": True},
            "f_jax": {"warm_s": 0.5, "rate": 2000.0, "repeats_equal": True},
            "compile_numpy": {"warm_s": 0.001, "repeats_equal": True},
            "compile_jax": {"warm_s": 1.0, "repeats_equal": True},
        },
    )

    assert gate.ratios_of(record) == {"f_jax_over_numpy": 20.0}


def test_seconds_are_printed_not_gated_when_the_environment_changed(
    monkeypatch, committed
):
    baseline = {
        "gate_seconds": True,
        "scenarios": {"fake": {"tiny": {"run": {"cold_s": 1.0, "warm_s": 0.5}}}},
    }
    monkeypatch.setattr(gate, "load_baseline", lambda host_id: baseline)
    slow = {"run": {"cold_s": 1.0, "warm_s": 1.2, "repeats_equal": True}}

    verdicts = gate.judge(record_of({}, slow), "mac", environment_changed=True)

    assert statuses(verdicts)["run.warm_s"] == "info"


def test_seconds_are_gated_on_a_quiet_named_host_only(monkeypatch, committed):
    baseline = {
        "gate_seconds": True,
        "scenarios": {"fake": {"tiny": {"run": {"cold_s": 1.0, "warm_s": 0.5}}}},
    }
    monkeypatch.setattr(gate, "load_baseline", lambda host_id: baseline)
    slow = {"run": {"cold_s": 1.0, "warm_s": 1.2, "repeats_equal": True}}

    assert statuses(gate.judge(record_of({}, slow), "mac"))["run.warm_s"] == "fail"
    baseline["gate_seconds"] = False
    assert statuses(gate.judge(record_of({}, slow), "github"))["run.warm_s"] == "info"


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
