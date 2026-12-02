import csv
from pathlib import Path
import tempfile
import unittest

from animate_simulation import load_data


class ReplaySelectionTest(unittest.TestCase):
    def write_batch(self, root, trajectories, *, legacy=False):
        rows = []
        for run, trajectory in enumerate(trajectories):
            for step, (crash, mode, count) in enumerate(trajectory):
                row = dict(run=run, step=step, ego_speed=20, crash=crash,
                           controller_mode=mode, condition="spoof_attacked")
                if not legacy:
                    row["crash_avoidance_count"] = count
                rows.append(row)
        path = Path(root) / "runs_attacked.csv"
        with path.open("w", newline="") as destination:
            writer = csv.DictWriter(destination, fieldnames=rows[0].keys())
            writer.writeheader()
            writer.writerows(rows)
        return path

    def test_selects_first_valid_avoidance_and_replays_from_beginning(self):
        with tempfile.TemporaryDirectory() as root:
            path = self.write_batch(root, [
                [(0, 0, 0), (1, 2, 0), (1, 6, 1)],  # post-crash: ignore
                [(0, 0, 0), (0, 6, 1), (0, 6, 1)],
                [(0, 0, 0), (0, 6, 1), (0, 6, 1)],
            ])
            rows = load_data(path, first_avoidance=True)
            self.assertEqual([1, 1, 1], [row["run"] for row in rows])
            self.assertEqual(0, rows[0]["step"])
            self.assertEqual(0, rows[0]["ego_speed_delta"])
            self.assertEqual(0, load_data(path, first_crash=True)[0]["run"])

    def test_same_tick_collision_is_valid_and_legacy_modes_are_supported(self):
        for legacy in (False, True):
            with self.subTest(legacy=legacy), tempfile.TemporaryDirectory() as root:
                path = self.write_batch(root, [[(0, 0, 0), (1, 6, 1)]], legacy=legacy)
                self.assertEqual(0, load_data(path, first_avoidance=True)[0]["run"])

    def test_missing_event_and_conflicting_selectors_give_clear_errors(self):
        with tempfile.TemporaryDirectory() as root:
            path = self.write_batch(root, [[(0, 0, 0), (0, 2, 0)]])
            with self.assertRaisesRegex(ValueError, "No run with crash avoidance"):
                load_data(path, first_avoidance=True)
            for options in (dict(run=0, first_avoidance=True),
                            dict(first_crash=True, first_avoidance=True), dict(run=-1)):
                with self.assertRaises(ValueError):
                    load_data(path, **options)


if __name__ == "__main__":
    unittest.main()
