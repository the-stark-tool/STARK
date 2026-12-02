import tempfile
from pathlib import Path
import unittest

import pandas as pd

from simulation_metrics import counted_crash_avoidances
from plot_distributions import load_runs
from plot_sweep_distributions import summarize_runs, write_summary


def trajectory(crashes, counts=None, modes=None, *, run=0, condition="attacked"):
    frame = pd.DataFrame({
        "run": run,
        "condition": condition,
        "step": range(len(crashes)),
        "crash": crashes,
        "controller_mode": modes if modes is not None else [0, *([6] * (len(crashes) - 1))],
        "ego_y": 6.0,
        "oncoming_ttc": 5.0,
        "attack_success": 0.0,
        "overtake_complete": 0.0,
        "abort_count": 1.0,
    })
    if counts is not None:
        frame["crash_avoidance_count"] = counts
        # Deliberately dirty flags ensure the readers recompute valid events.
        frame["crash_avoidance"] = 1.0
    return frame


class CrashAvoidanceCountingTest(unittest.TestCase):
    def test_logged_start_after_crash_is_excluded(self):
        frame = trajectory([0, 1, 1, 1], [0, 0, 1, 1])
        self.assertEqual([0, 0, 0, 0], counted_crash_avoidances(frame).tolist())

    def test_valid_start_survives_later_crash_and_counts_once(self):
        frame = trajectory([0, 0, 1, 1], [0, 1, 1, 1])
        self.assertEqual([0, 1, 1, 1], counted_crash_avoidances(frame).tolist())

    def test_start_on_collision_tick_counts_before_motion(self):
        frame = trajectory([0, 1, 1], [0, 1, 1])
        self.assertEqual([0, 1, 1], counted_crash_avoidances(frame).tolist())

    def test_legacy_mode_transition_after_crash_is_excluded(self):
        frame = trajectory([0, 1, 1, 1], modes=[0, 4, 6, 6])
        self.assertEqual([0, 0, 0, 0], counted_crash_avoidances(frame).tolist())

    def test_legacy_valid_mode_counts_once_and_survives_collision(self):
        frame = trajectory([0, 0, 1, 1], modes=[0, 6, 6, 6])
        self.assertEqual([0, 1, 1, 1], counted_crash_avoidances(frame).tolist())

    def test_conditions_and_runs_have_separate_histories_even_when_unsorted(self):
        nominal = trajectory([0, 1, 1], modes=[0, 4, 6], condition="nominal")
        attacked = trajectory([0, 0, 1], [0, 1, 1])
        second = trajectory([0, 1, 1], [0, 0, 1], run=1)
        frame = pd.concat([nominal, attacked, second], ignore_index=True)
        shuffled = frame.sample(frac=1, random_state=42)
        counts = counted_crash_avoidances(shuffled).sort_index()
        self.assertEqual([0, 0, 0, 0, 1, 1, 0, 0, 0], counts.tolist())

    def test_plot_readers_and_sweep_totals_exclude_late_maneuvers(self):
        frame = pd.concat([
            trajectory([0, 1, 1], [0, 0, 1], run=0),
            trajectory([0, 0, 1], [0, 1, 1], run=1),
            trajectory([0, 1, 1], [0, 1, 1], run=2),
        ], ignore_index=True)
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            attacked = root / "runs_attacked.csv"
            nominal = root / "runs_nominal.csv"
            frame.to_csv(attacked, index=False)
            trajectory([0, 0, 0], [0, 0, 0], modes=[0, 0, 0], condition="nominal").to_csv(
                nominal, index=False
            )
            runs, _ = summarize_runs(attacked)
            self.assertEqual([0, 1, 1], runs["crash_avoidance_count"].tolist())
            combined = load_runs(str(nominal), str(attacked))
            final = combined.groupby(["condition", "run"])["crash_avoidance"].max()
            self.assertEqual(0, final.loc[("nominal", 0)])
            self.assertEqual(0, final.loc[("attacked", 0)])
            self.assertEqual(1, final.loc[("attacked", 1)])
            conditions = pd.DataFrame([{
                "attack": "removal", "angle_degrees": 15.0,
                "success_probability": 0.85, "observed_attack_rate": 0.8,
            }])
            runs = runs.assign(attack="removal", angle_degrees=15.0, condition="attacked")
            destination = root / "sweep_summary.csv"
            write_summary(conditions, runs, destination)
            summary = pd.read_csv(destination).iloc[0]
            self.assertEqual(3, summary["crashes"])
            self.assertEqual(2, summary["crash_avoidances"])
            self.assertAlmostEqual(2 / 3, summary["crash_avoidance_rate"])


if __name__ == "__main__":
    unittest.main()
