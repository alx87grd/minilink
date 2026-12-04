"""The sweep's one table: each script, both sides, the numbers, the pictures, the wall times, and the pick a failure counts against.

Reads ``cases.tsv`` (today against the whole integrated prototype) and ``cases_graphics.tsv``
(today against today's library with the integrated graphics only), both written by
``compare_runs.py``; the pick column is the reading of each failure or moved number
(``CAUSES``, written from the runs' errors and stage C2's causes). Writes ``final_table.md``.

    python cleanroom/round3/integrate-sweep/final_table.py
"""

import csv
from pathlib import Path

HERE = Path(__file__).resolve().parent

# case -> what moved or failed, and the pick it counts against
CAUSES = {
    "examples_cartpole_swingup_trajopt": "moved: defect 1 fixed (179 iterations, feasible, J 9.97 against 12.20; C2)",
    "examples_drone_learns_to_fly_with_PPO": "printed: two numbers at 8e-16",
    "examples_game_mode_game_cartpole": "moved: the live physics step (C1 pick: RK4 at the frame, 2.4e-6 from a fine reference against today's 3.8e-5)",
    "examples_game_mode_game_offroad": "moved: the live physics step (C1 pick; today's step is calibrated per machine)",
    "examples_game_mode_game_ur5_setpoint": "printed: today's verbose panel not ported",
    "examples_pendulum_classical_control": "printed: the model's printout loses \"x (2)\" (expose_state goes)",
    "examples_pendulum_compare_planner": "moved: defect 2 (TrajOpt scored closed loop) and defect 9 (RRT's path cost is ∫g dt); C2",
    "examples_pendulum_mpc_autotuning": "moved: Adam's ε form (a decision, C2); 6 extra numbers",
    "examples_pendulum_pid_autotuning": "printed: e_int_min/e_int_max dropped (a decision, C2); gains identical",
    "examples_pendulum_value_iteration": "printed: the VI engine's progress lines; J* identical",
    "examples_racecar_dynamic_mpc": "moved: SLSQP's sensitivity to a 1e-14 change of its guess (C2); lap 27.8 against 28.6 m",
    "examples_racecar_kinematic_mppi": "adapted (control_cost= becomes alpha=, defect 8); lap arc 23.174 against 23.143",
    "jaxnet_femnet_dynamic": "two drawing commands fewer per clip (1,304 against 1,310): the first object's pose, not traced",
    "jaxnet_femnet_tow": "DEFECT, not fixed: discretize(diagram) integrates each block alone with its input held over the period (C1's flattening); the tow pull is off by up to 2.1e6 N",
    "teaching_dynamic_programming_double_integrator_minimum_time_value_iteration": "moved: defect 6 (VI edge cells), residual 0.47 to 0.0006 (C2)",
    "teaching_dynamic_programming_double_integrator_policy_evaluation": "moved: defect 6 (VI edge cells; C2)",
    "teaching_dynamic_programming_pendulum_cost_to_go_approximation": "moved: VI on float64 and edge cells (C2), J 4e-3",
    "teaching_mpc_racecar_lqr_to_mpc": "adapted (alpha=); moved: the MPPI lap; slower: the drawing re-solves the MPC at every frame (C1 pick: the held command is not in the state)",
    "teaching_reinforcement_learning_gymnasium_interface": "environment: no stable_baselines3 (both sides)",
    "teaching_reinforcement_learning_particle_gymnasium_environment": "an exercise stub (both sides)",
    "teaching_reinforcement_learning_pendulum_value_iteration_vs_lqr_vs_ppo_sb3": "environment: no torch (both sides)",
    "teaching_state_space_control_cartpole_dynamic_controller": "moved: eps=0.01 means finite differences (round 2 eps rule (b)), 7.9e-7",
    "teaching_state_space_control_cartpole_lqr": "moved: defect 1 (the swing-up reference; C2); TimeVaryingFeedback's r port gone (a decision)",
    "tutorials_advanced_01_discrete_and_hybrid": "core pick: SampledSystem's kind goes (round 2 core 3a)",
    "tutorials_advanced_02_optimal_control": "not built: RRT's search animation (round 2 keeps it as a callback)",
    "tutorials_advanced_03_mpc_and_mppi": "not built: MPPI's sampled-futures plot; the MPPI run moves (C2's MPPI)",
    "tutorials_advanced_04_reinforcement_learning": "printed: wall-clock times only",
    "tutorials_advanced_05_differentiable": "core pick: Compiled.rollout is keyword-only (round 2 core)",
    "tutorials_core_01_systems": "simulation pick: Simulator.solver_mode goes",
    "tutorials_core_06_compile_and_evaluate": "core pick: Compiled.rollout is keyword-only",
    "tutorials_core_07_program": "trajopt pick: the program-evaluator layer goes (opt.program_evaluator; round 2 trajopt 8)",
    "tutorials_core_08_planners": "moved: the MPC's z at 3e-6 relative (SLSQP's tolerance on the integrated transcription), not traced",
    "tutorials_core_09_plots_and_animations": "graphics pick 1: FigureSpec dropped (the .spec cells)",
    "tutorials_showcase_minilink": "not built: the trajectory optimization live plot as a callback (round 2 trajopt 9)",
    "workbench_prototypes_dynamic_supervisor_simulate": "slower beyond the timeout: the drawing re-solves the MPC at every frame (C1 pick; py-spy: 73 % of a 7.5 min window)",
    "workbench_prototypes_dynamic_supervisor_simulate_friction": "not built: multi-rate loops (round 2 core 3b)",
    "workbench_prototypes_dynamic_supervisor_evaluate": "the plant's input at the last sample is held, not read at the final state (5.4 at one sample)",
    "workbench_prototypes_dynamic_supervisor_dynamic_supervisor": "core pick detail: mpc % dt is a view that hides a diagram's attributes (driver.subsystems['mpc'].pv); today fails later on cyipopt",
    "workbench_prototypes_dynamic_supervisor_tune": "environment: no cyipopt (both sides); the judge's rows fixed on the way",
    "workbench_prototypes_friction_racecar_friction_estimation": "moved: the live physics step (C1 pick)",
    "workbench_prototypes_friction_racecar_mu_mpc": "slower: the drawing re-solves the MPC (C1 pick); the run moves 0.3 % (SLSQP, as racecar_dynamic_mpc)",
}

# Rows with no integrated record (the run was stopped by its timeout)
EXTRA = [
    "| workbench_prototypes_dynamic_supervisor_simulate | ok | timeout | 538.4 / > 2,400 | — | — | — | — | "
    + "slower beyond the timeout: the drawing re-solves the MPC at every frame (C1 pick; py-spy: 73 % of a 7.5 min window) |",
]


def main():
    integrated = rows_of("cases.tsv")
    graphics = rows_of("cases_graphics.tsv")
    lines = [
        "| Script | Today | Integrated | Wall today / integrated [s] | Numbers: identical / within / differ | "
        "Printed | Pictures (integrated) | Pictures (graphics only) | What moved or failed, and the pick |",
        "| --- | --- | --- | --- | --- | --- | --- | --- | --- |",
    ]
    for name, row in integrated.items():
        g = graphics.get(name)
        lines.append(
            f"| {name} | {row['today']} | {row['integrated']} | {row['today_s']} / {row['integrated_s']} | "
            f"{row['identical']} / {row['within']} / {row['differ']} | {row['printed']} | {row['pictures']} | "
            f"{g['pictures'] if g else '—'} | {CAUSES.get(name, '')} |"
        )
    lines.extend(EXTRA)
    (HERE / "final_table.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))


def rows_of(name):
    path = HERE / name
    if not path.exists():
        return {}
    with path.open() as f:
        return {row["case"]: row for row in csv.DictReader(f, delimiter="\t")}


if __name__ == "__main__":
    main()
