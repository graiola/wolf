"""Protect reset handoff and independent support-loss evidence gates."""

import gzip
import json
from pathlib import Path
import tempfile
import unittest

from contact_truth.compare import FEET, SAMPLE_NS
from run_spot_kinova_matrix import grading_directory
from spot_kinova_limits import ARM_JOINTS
from spot_kinova_matrix_evidence import grade_initialization_handoff, grade_support_watchdog


RELEASE = "[wolf_joint_position_reset_system] Released base and legs at simulation time 0.920 s."
INIT = [{"event": "state", "state": "INIT", "sim_seconds": 5.965}]


class GradingDirectoryTest(unittest.TestCase):
    def test_reports_are_written_outside_the_recording(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            recording = root / "trial"
            recording.mkdir()
            trace = recording / "trace.jsonl"
            trace.write_text("{}\n")
            recording.chmod(0o555)
            try:
                grades = grading_directory(recording, root / "replay")
                self.assertEqual((grades / "trace.jsonl").read_text(), trace.read_text())
                (grades / "initialization-handoff-grade.json").write_text("{}\n")
                self.assertFalse((recording / "initialization-handoff-grade.json").exists())
            finally:
                recording.chmod(0o755)


class HandoffGradeTest(unittest.TestCase):
    def test_release_must_be_single_and_precede_first_controlled_init(self):
        self.assertEqual(grade_initialization_handoff(INIT, RELEASE)["status"], "PASS")
        for log in ("", RELEASE + "\n" + RELEASE, RELEASE.replace("0.920", "5.965"),
                    RELEASE + "\n[wolf_joint_position_reset_system] Stopping after reset timeout."):
            with self.subTest(log=log):
                self.assertEqual(grade_initialization_handoff(INIT, log)["status"], "FAIL")

    def test_no_controlled_init_does_not_pass(self):
        self.assertEqual(grade_initialization_handoff([], RELEASE)["status"], "FAIL")


class SupportWatchdogGradeTest(unittest.TestCase):
    def grade(self, extra_lost=False, missing_heartbeat=False):
        event = {"removed_support": "lf_foot", "started_at": 1.0, "idle_at": 1.013, "idle": True,
                 "fresh_stance_policies": 5, "commanded_arm_efforts": dict.fromkeys(ARM_JOINTS, 0.0)}
        with tempfile.TemporaryDirectory() as temporary:
            aligned = Path(temporary) / "aligned.jsonl.gz"
            with gzip.open(aligned, "wt") as stream:
                for index in range(4):
                    if index == 2 and missing_heartbeat:
                        continue
                    feet = {name: {"truth": not (name == "lf_foot" and index > 0)} for name in FEET}
                    if extra_lost and index == 3:
                        feet["rh_foot"]["truth"] = False
                    print(json.dumps({"stamp_ns": 10**9 + index * SAMPLE_NS, "feet": feet}), file=stream)
            return grade_support_watchdog(aligned, event, "Coupled MPC lost scheduled support at lf_foot")

    def test_three_other_feet_remain_supported_through_idle(self):
        result = self.grade()
        self.assertEqual(result["status"], "PASS")
        self.assertEqual(result["physical_support_loss_to_idle_ms"], 9)
        self.assertEqual(result["expected_heartbeats"], 3)
        self.assertEqual(result["isolated_heartbeats"], 3)

    def test_second_foot_loss_or_missing_heartbeat_fails(self):
        self.assertEqual(self.grade(extra_lost=True)["status"], "FAIL")
        self.assertEqual(self.grade(missing_heartbeat=True)["status"], "FAIL")


if __name__ == "__main__":
    unittest.main()
