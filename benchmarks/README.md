# Benchmarks

Twelve scenarios guard the speed and the accuracy of minilink's compute-heavy tools, each a
tool on a plant written like a demo. The same scripts benchmark a machine, and six
comparisons put the options of a tool side by side. Not collected by pytest, not shipped in
the pip package; the modules import minilink exactly as a user does.

## The three users

| User | Entry | What happens |
| --- | --- | --- |
| The maintainer | open a scenario, `scenarios/mpc_racecar.py`, and Run; or [`run_all.py`](run_all.py), a list of names at the top; [`run_save_all.py`](run_save_all.py) runs a list and saves the machine's report | that scenario's numbers on this machine, beside the known hosts'; the saved report |
| An agent | `python -m benchmarks check` | every scenario at `tiny`, gated: pass or fail per number, the host named first, the exit code |
| CI | the `medium` job's scenarios part: `python -m benchmarks check --size tiny --against <base>` | the change against its base in the same job; the report uploaded as an artifact |

## The commands

From the repo root, in an environment with JAX (the full install of the README). A
baseline is recorded in the pinned speed environment (below); a check runs anywhere and
says when it is not in it.

```bash
python -m benchmarks check                                  # every scenario, tiny, gated
python -m benchmarks check mpc_racecar ppo_drone --size full
python -m benchmarks check --against dev                    # this checkout against another commit
python -m benchmarks report --size full                     # every scenario, full, saved by date, host and commit
python -m benchmarks report --host mac_m3 --save-baseline   # the same, and the step that makes a machine a known host
python -m benchmarks compare ode_solvers                    # one comparison's table
python benchmarks/scenarios/mpc_racecar.py --size tiny      # one scenario from its file (full by default)
```

`check --update-values` writes the scenarios' values and JAX-over-NumPy ratios as the
committed reference, [`values.json`](values.json): run it only after an intentional change,
and read the diff before committing it. A known host's long-run values are its own, written
by `report --save-baseline`; `values.json` keeps them for reading only.

## What a scenario measures

`harness.measure(call, values)` calls once cold and three times warm in a fresh process:

| Number | Meaning |
| --- | --- |
| `cold_s` | the first call: tracing, compiling, caches filled |
| `warm_s` | the fastest of the three warm calls |
| `compile_s` | `cold_s - warm_s` |
| `repeats_equal` | the three warm calls give their values bit for bit |
| the rate | the work of one call over `warm_s`: simulated seconds, rollouts, sweeps, steps |

## The gate

| Number | Compared with | Rule |
| --- | --- | --- |
| A one-step value (one evaluation, one integration step, one converged solve) | [`values.json`](values.json), the same on every host | the scenario's `TOLERANCE` per value, else `rtol = 1e-6`; a failure on any host |
| A long run's value (the end of a closed loop or a training, named in the scenario's `LONG_RUN`): another processor's rounding grows along it | with `--against`, the base commit's run beside it; else this host's own, in its baseline, on a quiet named machine in the baseline's environment | the same tolerance; anywhere else (a shared machine, another environment, no baseline) printed and not gated |
| `repeats_equal` | `True` | a failure on any host |
| JAX against NumPy, in the same run | the ratio in `values.json` | fails under a third of it; gated on every host |
| `warm_s` | this host's baseline, `baselines/<host_id>.json` | over twice the baseline fails, on a quiet named machine only; a time under 0.05 s is not gated |
| `cold_s` | this host's baseline | over five times fails, on the same machines: compile time moves with the JAX version |
| `warm_s`, with `--against REF` | the other commit, run alternating with this one in the same minutes, three rounds a side, the fastest of each side compared | over 1.5 times the other's fails: CI's speed gate, where no stored second is gated |

**The machine is known.** Every run reads a host record: a short name, the machine, its
accelerator, the software and the commit. The name is given (`--host mac_m3`) or detected:
`github_ubuntu` on GitHub Actions, `colab_<gpu>` on Colab, `cloud_agent` on a cloud agent's
machine, else `unknown_<os>_<machine>`. On a host with no baseline, nothing is compared in
seconds: each time is printed beside every known host's, so a slow machine is not read as a
regression.

**The environment is known.** The same machine runs at another speed in another
environment: the same versions built by conda-forge or shipped as pip wheels differ by
over twenty times on one scenario. The host record holds, beside the versions of Python,
numpy, SciPy, JAX, jaxlib, cyipopt and PyTorch, the environment under them:

| Field | What it says |
| --- | --- |
| `manager`, `name` | `conda`, `venv` or `system`, and the environment's folder name |
| `sources` | each package's installer, as its metadata records it: `pip` or `conda` |
| `blas` | the BLAS numpy and SciPy were each built against, and the BLAS, LAPACK and OpenMP libraries loaded once both have run a product (Linux and macOS; a pip SciPy beside a conda numpy carries a second BLAS) |
| `threads` | the thread variables that are set (`OMP_NUM_THREADS`, `MKL_NUM_THREADS` and the like) |

When the software differs from the one in this host's baseline (a version, an installer, a
BLAS, a thread variable; the environment's name aside), the run says what changed and its
seconds and its long-run values are printed, not gated: record the baseline again in the
new environment. One-step values are gated as before. Saving a baseline in another
environment drops the entries the old one recorded, so a baseline never mixes two.

**The speed environment is pinned.** The scenarios need only numpy, SciPy, JAX and
matplotlib, so the environment every baseline is recorded in is a set of pip wheels at
exact versions, [`requirements.txt`](requirements.txt), on Python 3.13: the same binaries
on every machine. It is created once per machine, outside the repository:

```bash
python3.13 -m venv ~/.venvs/minilink-bench
~/.venvs/minilink-bench/bin/pip install -r benchmarks/requirements.txt
~/.venvs/minilink-bench/bin/pip install -e . --no-deps
~/.venvs/minilink-bench/bin/python -m benchmarks report --size tiny --host mac_m3 --save-baseline
~/.venvs/minilink-bench/bin/python -m benchmarks report --size full --host mac_m3 --save-baseline
```

CI's scenarios run in it too. A run in another environment prints how it differs from the
pins, and, where it differs from the baseline's environment, its seconds are not gated. A
change of a pinned version changes the speed environment: every known host records its
baseline again in it.

## The scenarios

| File | Tool on a plant | `tiny` | `full` |
| --- | --- | --- | --- |
| `simulation_racecar_loop` | a diagram closed loop (Stanley steering, PI speed) on the dynamic racecar, NumPy and JAX | a short run, longer on JAX | runs of a few laps |
| `simulation_batch_family` | `rollout_batch` on the pendulum, plain and over a family of rod lengths | 2 000 rollouts | 20 000 |
| `compile_dense_diagram` | compiling a large random diagram and calling its `f`, NumPy and JAX | 50 blocks | 200 |
| `trajopt_cartpole_collocation` | direct collocation on the cart-pole swing-up, JAX | 20 intervals | 40 |
| `trajopt_pendulum_shooting` | multiple shooting on the pendulum swing-up, NumPy (the Basic install's path) | 10 intervals | 25 |
| `mpc_racecar` | trajectory-optimization MPC in a sampled loop on the dynamic racecar | 0.5 s | 8 s |
| `mppi_racecar` | MPPI on the kinematic model, closed on the racecar | 1 s | 8 s |
| `value_iteration_pendulum` | value iteration on the pendulum grid, NumPy and JAX, and their agreement | 101 × 101 | 201 × 201 |
| `ppo_drone` | a PPO training to hover the planar drone | 64 environments, one update | 1 024, four |
| `dynamics_ur5_arm` | the UR5's `f` and inverse dynamics, and an impedance loop, NumPy and JAX | thousands of calls, more on JAX | three to ten times more |
| `gradient_pid_autotuning` | `jax.grad` through a PID loop on the pendulum, and the tuning by `Optimizer` | 5 s horizon | 20 s |
| `evaluation_cartpole_lqg` | `problem.evaluate` of an LQG compensator over random starts, JAX | 200 trials | 5 000 |

The `full` sizes take a large batch where a GPU pays (the rollouts, the PPO environments): a
small problem says nothing of a GPU.

**Adding a scenario:** a file in `scenarios/` with `SIZES`, a `scenario(size)` that calls
`measure` once per timed call, a `TOLERANCE` for a value that may move across processors, a
`LONG_RUN` naming the values after a loop or a training beside a one-step value that checks
the same math, and
`if __name__ == "__main__": report(scenario)`; its name in `harness.SCENARIOS`; then
`python -m benchmarks check NAME --update-values` for both sizes. A `tiny` call lasts a few
tenths of a second warm, a few seconds at most: a time of milliseconds is mostly noise.

## A machine's report

`python -m benchmarks report --host NAME --size full` writes
`reports/<date>_<host>_<commit>_full.json` and the same as a Markdown table. A named host's
report (the Mac, a Colab GPU, a workstation) is committed, so the machines' history reads
on GitHub; an unknown host's is left untracked. The GitHub machine's reports are artifacts
of their job, never committed; the nightly run also writes its baseline at both sizes,
`baselines/github_ubuntu.json` (its seconds never gated), uploaded with the report and
committed by hand when the machine's times are worth refreshing. `--save-baseline` also writes `baselines/<host_id>.json`
(`--shared-machine` for a machine whose seconds should not be gated).

**On Colab,** two lines in a cell, on a GPU runtime:

```bash
!git clone -b dev https://github.com/alx87grd/minilink && pip install -q -e "./minilink[full]"
!cd minilink && python -m benchmarks report --size full
```

Colab's own JAX sees the GPU; the report's first lines name the accelerator. Download the two files of `minilink/benchmarks/reports/` and commit them by hand.

## The comparisons

`comparisons/`, one script per question, each a table of every option on a standard problem,
printed and saved in `reports/comparisons/` (untracked). Never gated: run one when its
question is asked.

| Script | Rows | Columns |
| --- | --- | --- |
| `ode_solvers` | every solver, on NumPy and on JAX | error against a tight reference, time, evaluations of `f` |
| `backends` | the scenarios' NumPy and JAX pairs | cold, warm, the ratio |
| `transcriptions` | collocation, multiple and single shooting, by method and backend | cost, iterations, time, residual |
| `optimizer_methods` | every `Optimizer` method on textbook programs | distance to the optimum, iterations, time |
| `value_iteration_backends` | the engines by grid size | time per sweep, agreement of `J` and the policy |
| `rl_methods` | PPO and SAC on two plants | cost along the training, steps per second |

`harness.table(rows, run)` is their one tool: `rows` maps a label to its options, `run`
returns the row's cells, and a row that raises shows its error and the table goes on.

## Layout

| Path | Role |
| --- | --- |
| `__main__.py` | the command line: check, report, compare |
| `harness.py` | `measure`, a scenario's run in a fresh process, `report`, `table` |
| `host.py` | the host record and its detection |
| `gate.py` | the rules, the values and the baselines |
| `run_all.py` | the maintainer's file: a list of scenario names, run and gated |
| `run_save_all.py` | the same list, run and saved as this machine's report (and, on request, its baseline) |
| `scenarios/` | the twelve scenarios |
| `comparisons/` | the six comparisons |
| `values.json` | the committed values and ratios, by scenario and size |
| `baselines/` | one file per known host |
| `reports/` | the named hosts' saved reports |
