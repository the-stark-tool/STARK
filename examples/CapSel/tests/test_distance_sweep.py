import os
from pathlib import Path
import tempfile
import unittest

import pandas as pd

from plot_sweep_distributions import (ANGLE_TICKS, find_sweep_summaries, load_sweep,
                                      outcome_series, write_summary)
from plot_spoof_heatmaps import summarize_heatmaps


def write_result(batch, attack, angle, distance=None):
    name = f"{attack}_{angle:g}deg".replace(".", "_")
    folder = batch / name
    folder.mkdir(parents=True, exist_ok=True)
    pd.DataFrame([dict(attack=attack.upper(), attacker_bearing_degrees=angle,
                       spoof_distance=distance, success_probability=0.5)]).to_csv(
        folder / 'attack_summary.csv', index=False)
    nominal = pd.DataFrame(dict(
        run=[0, 0, 0], step=[0, 1, 2], ego_x=[0, 20, 40], ego_y=2.0, ego_speed=20.0,
        lead_x=[100, 110, 120], lead_y=2.0, lead_speed=10.0,
        oncoming_ttc=10.0, crash=0.0, controller_mode=[0, 1, 3], attack_success=0.0,
        overtake_complete=[0, 0, 1], abort_count=0.0, crash_avoidance_count=0.0,
    ))
    nominal.to_csv(folder / 'runs_nominal.csv', index=False)
    attacked = nominal.copy()
    if attack == 'spoof' and distance < 220:
        attacked['controller_mode'] = [0, 6, 6]
        attacked['crash_avoidance_count'] = [0, 1, 1]
        attacked['abort_count'] = [0, 1, 1]
        attacked['overtake_complete'] = 0
    attacked.to_csv(folder / 'runs_attacked.csv', index=False)
    (folder / 'crash_count.txt').write_text('0/1\n')
    (folder / 'crash_avoidance_count.txt').write_text('0/1\n')
    return folder


def write_grid(root, distances=(80.0, 250.0), skip_last=False):
    manifest = []
    results = []
    for distance in distances:
        for angle in ANGLE_TICKS:
            manifest.append(dict(spoof_distance=distance, attacker_bearing_degrees=angle,
                                 relative_directory=f'distance_{distance}/spoof_{angle:g}deg'))
            if skip_last and distance == distances[-1] and angle == ANGLE_TICKS[-1]:
                continue
            results.append(write_result(root / f'distance_{distance}', 'spoof', angle, distance))
    pd.DataFrame(manifest).to_csv(root / 'sweep_manifest.csv', index=False)
    return results


class DistanceSweepTest(unittest.TestCase):
    def test_all_completed_includes_earlier_distances_outside_latest_manifest(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            write_grid(root, distances=(150.0, 250.0), skip_last=True)
            for angle in ANGLE_TICKS:
                write_result(root / 'distance_100.0', 'spoof', angle, 100)
            self.assertEqual(17, len(find_sweep_summaries(root)))
            self.assertEqual(26, len(find_sweep_summaries(root, include_all_completed=True)))
            conditions, runs = load_sweep(root, include_all_completed=True)
            self.assertEqual({100, 150, 250}, set(conditions.spoof_distance))
            summary = summarize_heatmaps(runs)
            self.assertEqual(26, len(summary))
            self.assertTrue(summary[summary.spoof_distance == 100].crash_avoidances_percent.eq(100).all())
            self.assertTrue(summary[summary.spoof_distance == 250].completed_percent.eq(100).all())

    def test_heatmaps_pair_completed_runs_and_do_not_classify_crashes_as_unfinished(self):
        records = []
        for condition, completion, crashes, avoidance in (
            ('nominal', [10, 30, 40, 50], [0, 0, 0, 0], [0, 0, 0, 0]),
            ('attacked', [15, float('nan'), 99, float('nan')], [0, 0, 1, 0], [0, 1, 0, 0]),
        ):
            for run in range(4):
                records.append(dict(attack='spoof', condition=condition, spoof_distance=150,
                                    angle_degrees=7.5, run=run, crash=crashes[run],
                                    crash_avoidance=avoidance[run], completion_step=completion[run],
                                    crash_free_completion=int(pd.notna(completion[run]) and not crashes[run])))
        frame = pd.DataFrame(records)
        # A duplicate nominal cell must not reweight the paired baseline.
        frame = pd.concat([frame, frame[frame.condition == 'nominal'].assign(angle_degrees=10)])
        summary = summarize_heatmaps(frame).iloc[0]
        self.assertEqual(4, summary.runs)
        self.assertEqual(25, summary.crashes_percent)
        self.assertEqual(25, summary.crash_avoidances_percent)
        self.assertEqual(25, summary.completed_percent)
        self.assertEqual(25, summary.unfinished_percent)
        self.assertEqual(1, summary.paired_completions)
        self.assertEqual(5, summary.mean_paired_completion_delay)

    def test_grid_and_removal_load_together_without_pooling_distances(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            grid = root / 'spoof_seed_42_distance_sweep'
            write_grid(grid)
            for angle in ANGLE_TICKS:
                write_result(root / 'removal_seed_42', 'removal', angle)
            self.assertEqual(27, len(find_sweep_summaries(root)))
            conditions, runs = load_sweep(root)
            self.assertEqual(27, len(conditions))
            spoof = runs[runs.attack == 'spoof']
            curves = list(outcome_series(spoof, '#D97706'))
            self.assertEqual(3, len(curves))
            self.assertEqual(9, len(curves[0][0]), 'nominal runs must not be duplicated by distance')
            self.assertEqual([1, 0], [int(values.crash_avoidance.iloc[0]) for values, *_ in curves[1:]])
            target = root / 'summary.csv'
            write_summary(conditions, runs, target)
            summary = pd.read_csv(target)
            self.assertEqual(54, len(summary))
            attacked = summary[(summary.attack == 'spoof') & (summary.condition == 'attacked')]
            self.assertTrue(attacked[attacked.spoof_distance == 80].crash_avoidance_rate.eq(1).all())
            self.assertTrue(attacked[attacked.spoof_distance == 250].crash_avoidance_rate.eq(0).all())
            self.assertEqual(18, len(summary[summary.attack == 'removal']))

    def test_partial_new_grid_does_not_replace_an_older_complete_sweep(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            for angle in ANGLE_TICKS:
                folder = write_result(root / 'old_spoof', 'spoof', angle, 219)
                os.utime(folder / 'attack_summary.csv', (100, 100))
            grid = root / 'new_spoof_distance_sweep'
            write_grid(grid, skip_last=True)
            selected = find_sweep_summaries(root)
            self.assertEqual(9, len(selected))
            self.assertTrue(all(path.parent.parent == root / 'old_spoof' for path in selected))
            pending = write_result(grid / 'distance_250.0', 'spoof', 20, 250)
            (pending / 'crash_avoidance_count.txt').unlink()
            self.assertEqual(9, len(find_sweep_summaries(root)))
            (pending / 'crash_avoidance_count.txt').write_text('0/1\n')
            # A leftover result from a previous list must not join the new grid.
            write_result(grid / 'distance_300.0', 'spoof', 0, 300)
            selected = find_sweep_summaries(root)
            self.assertEqual(18, len(selected))
            self.assertTrue(all(path.parent.parent.parent == grid for path in selected))

    def test_different_nominal_trajectories_are_rejected(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            results = write_grid(root)
            nominal = pd.read_csv(results[-1] / 'runs_nominal.csv')
            nominal.loc[1, 'ego_x'] = 999
            nominal.to_csv(results[-1] / 'runs_nominal.csv', index=False)
            with self.assertRaisesRegex(ValueError, 'different saved nominal'):
                load_sweep(root)


if __name__ == '__main__':
    unittest.main()
