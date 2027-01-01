"""Check clock isolation and missing-sample accounting in the contact comparison."""

import io
import json
import unittest
from xml.etree import ElementTree

from contact_truth.compare import FEET, SAMPLE_NS, contact_edges, epochs, match_edges, report
from contact_truth.stand_down import stand_down_report
from contact_truth.grade_trot import grade_trot
from contact_truth.grade_recess import grade_recess
from contact_truth.grade_stance import grade_stance
from contact_truth.prepare_world import contact_test_ground


class RecessFixtureTest(unittest.TestCase):
    def test_open_gap_omits_only_the_recess_tile(self):
        for open_recess in (False, True):
            with self.subTest(open_recess=open_recess):
                world = ElementTree.fromstring(
                    '<world><model name="ground_plane"><link><collision><surface/>'
                    '</collision></link></model></world>'
                )
                contact_test_ground(world, 0.0 if open_recess else 0.08, "lf_foot", open_recess)
                names = {tile.get("name") for tile in world.findall("./model/link/collision")}
                self.assertEqual(names - {"recess"}, {"before", "after", "inside", "outside"})
                self.assertEqual("recess" in names, not open_recess)

    def test_removable_support_is_its_own_model(self):
        world = ElementTree.fromstring(
            '<world><model name="ground_plane"><link><collision><surface/>'
            '</collision></link></model></world>'
        )
        contact_test_ground(world, 0.0, "lf_foot", False, removable_stand_support=True)
        self.assertIsNone(world.find("./model[@name='ground_plane']/link/collision[@name='recess']"))
        tile = world.find("./model[@name='qualification_support_tile']")
        self.assertIsNotNone(tile)
        self.assertEqual(tile.findtext("static"), "true")
        self.assertIsNotNone(tile.find("./link/collision[@name='recess']"))


def controller_contact(stamp, contact):
    return {"stamp_ns": stamp, "kind": "contacts", "feet": {
        foot: {"estimated": contact, "planned": True, "force_world_n": [0.0, 0.0, 30.0]}
        for foot in FEET
    }}


class ContactTruthComparisonTest(unittest.TestCase):
    def test_reset_does_not_match_an_earlier_controller_epoch(self):
        truth = epochs([(0, [0] * 4), (SAMPLE_NS, [0] * 4), (0, [1] * 4)])
        estimates = [controller_contact(0, True), controller_contact(SAMPLE_NS, False)]
        aligned = io.StringIO()
        result = report(truth, estimates, start=0, end=2 * SAMPLE_NS,
                        tolerance=0, edge_window=SAMPLE_NS, aligned=aligned)
        self.assertEqual(len(result["epochs"]), 2)
        self.assertEqual(result["feet"]["lf_foot"]["false_support"], 1)
        self.assertEqual(result["feet"]["lf_foot"]["estimate_unavailable"], 1)
        self.assertIsNone(result["feet"]["lf_foot"]["unsupported_wbc_ns"])
        self.assertIsNone(json.loads(aligned.getvalue().splitlines()[-1])["feet"]["lf_foot"]["estimated"])

    def test_missing_truth_does_not_accrue_unsupported_duration(self):
        truth = epochs([(0, [0] * 4), (2 * SAMPLE_NS, [-1] * 4), (3 * SAMPLE_NS, [0] * 4),
                        (4 * SAMPLE_NS, [1] * 4)])
        estimates = [controller_contact(0, True)]
        estimates.extend({"stamp_ns": stamp, "kind": "support", "feet": dict.fromkeys(FEET, True)}
                         for stamp in (0, 2 * SAMPLE_NS, 3 * SAMPLE_NS))
        result = report(truth, estimates, start=0, end=5 * SAMPLE_NS,
                        tolerance=0, edge_window=SAMPLE_NS, aligned=None)
        self.assertEqual(result["epochs"][0]["missing_truth_heartbeats"], 1)
        self.assertEqual(result["feet"]["lf_foot"]["truth_unavailable"], 1)
        self.assertEqual(result["feet"]["lf_foot"]["unsupported_wbc_ns"], SAMPLE_NS)

    def test_scored_window_counts_missing_boundary_heartbeats(self):
        stamps = [tick * SAMPLE_NS for tick in range(10, 990)]
        truth = epochs((stamp, [1] * 4) for stamp in stamps)
        telemetry = [controller_contact(stamp, True) for stamp in stamps]
        telemetry.extend({"stamp_ns": stamp, "kind": "support", "feet": dict.fromkeys(FEET, True)}
                         for stamp in stamps)
        result = report(truth, telemetry, start=0, end=1000 * SAMPLE_NS,
                        tolerance=0, edge_window=SAMPLE_NS, aligned=None)
        self.assertEqual(result["observed_heartbeats"], 980)
        self.assertEqual(result["expected_heartbeats"], 1000)
        foot = grade_trot(result, nominal_swing_ms=333)["feet"]["lf_foot"]
        self.assertEqual(foot["coverage"], 0.98)
        self.assertEqual(foot["support_coverage"], 0.98)
        self.assertIn("telemetry coverage", foot["failures"])
        self.assertEqual(grade_stance(result)["status"], "FAIL")

    def test_settled_stance_requires_selected_support_for_each_foot(self):
        truth = epochs([(4 * SAMPLE_NS, [1] * 4)])
        support = {"stamp_ns": 4 * SAMPLE_NS, "kind": "support", "feet": dict.fromkeys(FEET, True)}
        telemetry = [controller_contact(4 * SAMPLE_NS, True), support]

        def result():
            return grade_stance(report(truth, telemetry, start=4 * SAMPLE_NS, end=5 * SAMPLE_NS,
                                       tolerance=0, edge_window=SAMPLE_NS, aligned=None))

        self.assertEqual(result()["status"], "PASS")
        support["feet"]["lf_foot"] = False
        self.assertEqual(result()["status"], "FAIL")
        self.assertEqual(result()["feet"]["lf_foot"]["disagreements"], 1)

    def test_brief_geometric_contact_does_not_count_as_a_sustained_edge(self):
        flags = [False, False, False, True, False, True, True, True, False, False, False]
        edges = contact_edges([(tick * SAMPLE_NS, flag) for tick, flag in enumerate(flags)], 3)
        self.assertEqual(edges, {True: [5 * SAMPLE_NS], False: [8 * SAMPLE_NS]})

    def test_stand_down_waits_for_selected_and_observed_support(self):
        def sample(tick, height, supported):
            feet = {foot: {"truth": supported, "estimated": supported, "selected_support": supported,
                           "planned": supported} for foot in FEET}
            return {"epoch": 0, "stamp_ns": tick * SAMPLE_NS, "state": "STANDING_DOWN" if tick else "ACTIVE",
                    "waist_height_reference_m": height, "feet": feet}

        frames = [sample(0, 0.5, False)]
        frames.extend(sample(tick, 0.5, True) for tick in range(1, 17))
        frames.append(sample(17, 0.499, True))
        self.assertEqual(stand_down_report(frames)["status"], "PASS")
        frames[0]["feet"]["lf_foot"]["planned"] = True
        frames[1]["feet"]["lf_foot"]["planned"] = False
        self.assertEqual(stand_down_report(frames)["status"], "PASS")
        frames[2]["feet"]["rh_foot"]["planned"] = False
        self.assertEqual(stand_down_report(frames)["status"], "FAIL")
        frames[2]["feet"]["rh_foot"]["planned"] = True
        frames[1]["waist_height_reference_m"] = 0.49
        self.assertEqual(stand_down_report(frames)["status"], "FAIL")

    def test_trot_requires_coverage_and_bounds_unsupported_time(self):
        metrics = {"matched": 1000, "truth_no_contact": 300, "truth_contact": 700,
                   "false_support": 15, "missed_support": 70, "unsupported_wbc_ns": 10_000_000,
                   "longest_unsupported_wbc_ns": 8_000_000, "support_unavailable": 0,
                   "sustained_touchdown": {"delay_ms": [2, 35]}, "sustained_liftoff": {"delay_ms": [-32, 4]}}
        summary = {"epochs": [{"start_ns": 0, "end_ns": 999 * SAMPLE_NS}],
                   "feet": {foot: dict(metrics) for foot in FEET}}
        self.assertEqual(grade_trot(summary, nominal_swing_ms=222)["status"], "PASS")
        summary["feet"]["lf_foot"]["longest_unsupported_wbc_ns"] = 56_000_000
        summary["feet"]["lh_foot"]["support_unavailable"] = 9
        result = grade_trot(summary, nominal_swing_ms=222)
        self.assertEqual(result["feet"]["lf_foot"]["failures"], ["longest WBC support without ground contact"])
        self.assertEqual(result["feet"]["lh_foot"]["failures"], ["telemetry coverage"])
        self.assertEqual(result["status"], "FAIL")

    def test_recess_requires_physical_approach_before_outcome(self):
        def sample(tick, position, touching):
            foot = {"physics_position_m": position, "planned": True, "truth": touching,
                    "estimated": touching, "selected_support": touching}
            return {"stamp_ns": tick * SAMPLE_NS, "state": "ACTIVE", "feet": {"lf_foot": foot}}

        flat = [sample(0, [0.39, 0.25, 0.06], False), sample(1, [0.39, 0.25, 0.02], True)]
        self.assertEqual(grade_recess(flat, missed=False, fault_observed=False)["status"], "FAIL")
        late = [sample(0, [0.48, 0.25, 0.06], False), sample(1, [0.48, 0.25, 0.01], True)]
        self.assertEqual(grade_recess(late, missed=False, fault_observed=False)["status"], "PASS")
        self.assertEqual(grade_recess(late[:1], missed=True, fault_observed=True)["status"], "PASS")

    def test_edge_match_retains_unmatched_events(self):
        self.assertEqual(match_edges([10, 28, 90], [1, 12, 70, 91], 3),
                         {"delay_ms": [0.0, 0.0],
                          "unmatched_truth": 1, "unmatched_truth_stamps_ns": [28],
                          "unmatched_estimates": 2, "unmatched_estimates_stamps_ns": [1, 70]})


if __name__ == "__main__":
    unittest.main()
