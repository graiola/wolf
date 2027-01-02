"""Regression cases for deadline coverage and intentional process pauses."""

import csv
from pathlib import Path
import tempfile
import unittest

from spot_kinova_deadline import BUDGET_NS, grade_deadline


class DeadlineGradeTest(unittest.TestCase):
    def grade(self, updates, summaries, trace=()):
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "timing.csv"
            with path.open("w", newline="") as stream:
                writer = csv.writer(stream)
                writer.writerow(("session", "update", "start_ns", "finish_ns", "deadline_ns"))
                writer.writerows((session, update, begin, begin + duration, begin + BUDGET_NS)
                                 for session, update, begin, duration in updates)
            return grade_deadline(path, trace, summaries)

    def test_injected_pause_remains_visible_without_hiding_ordinary_misses(self):
        updates = [(1, 1, 1, BUDGET_NS), (1, 2, 20_000_000, 30_000_000)]
        records = [{"updates": 2, "measured": 2, "misses": 1}]
        trace = [{"event": "planner_pause_wall", "monotonic_ns": 25_000_000},
                 {"event": "planner_resume_wall", "monotonic_ns": 45_000_000}]
        result = self.grade(updates, records, trace)
        self.assertEqual(result["status"], "PASS")
        self.assertEqual(result["all_solves"]["misses"], 1)
        self.assertEqual(result["ordinary_solves"]["misses"], 0)
        self.assertEqual(result["solves_intersecting_injected_pause"]["misses"], 1)
        self.assertEqual(self.grade(updates, records)["status"], "FAIL")

    def test_missing_raw_sample_cannot_pass_even_when_summary_has_no_miss(self):
        result = self.grade([(1, 1, 1, BUDGET_NS)], [{"updates": 2, "measured": 1, "misses": 0}])
        self.assertEqual(result["status"], "FAIL")
        self.assertFalse(result["shutdown_summaries_match_csv"])

    def test_first_update_in_each_session_has_no_start_interval(self):
        updates = [(1, 1, 1, BUDGET_NS), (1, 2, 10_000_001, BUDGET_NS), (2, 1, 100_000_001, BUDGET_NS)]
        result = self.grade(updates, [{"updates": 2, "measured": 2, "misses": 0},
                                      {"updates": 1, "measured": 1, "misses": 0}])
        self.assertEqual(result["status"], "PASS")
        self.assertEqual(result["start_intervals_ms"]["samples"], 1)
        self.assertEqual(result["start_intervals_ms"]["p99_ms"], 10.0)

    def test_partial_fault_injection_metadata_cannot_pass(self):
        with self.assertRaisesRegex(ValueError, "Incomplete"):
            self.grade([(1, 1, 1, BUDGET_NS)], [{"updates": 1, "measured": 1, "misses": 0}],
                       [{"event": "planner_pause_wall", "monotonic_ns": 10}])


if __name__ == "__main__":
    unittest.main()
