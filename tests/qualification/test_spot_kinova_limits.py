import copy
import unittest

from spot_kinova_limits import ARM_JOINTS, CONTROLLED_STATES, arm_limits, evaluate, replay


MODEL = "<robot name='limits'>" + "".join(
    f"<joint name='{name}' type='{kind}'>"
    "<limit lower='0' upper='5.67232' velocity='0.62831853' effort='40'/>"
    "</joint>"
    for name, kind in zip(ARM_JOINTS, ("continuous", "revolute", "revolute", "continuous"))
) + "</robot>"
SAFE = {
    state: {name: [1.0, 5.0, 0.2, 20.0] for name in ARM_JOINTS}
    for state in CONTROLLED_STATES
}


class LimitsTest(unittest.TestCase):
    def test_exact_published_limits_are_inclusive(self):
        samples = copy.deepcopy(SAFE)
        samples["ACTIVE"]["kinova_joint_1"][0:2] = [-10.0, 10.0]
        samples["STANDING_DOWN"]["kinova_joint_3"] = [0.0, 5.67232, 0.62831853, 40.0]
        self.assertEqual(evaluate(arm_limits(MODEL), samples), [])

    def test_stand_down_position_velocity_and_effort_each_fail(self):
        samples = copy.deepcopy(SAFE)
        samples["STANDING_DOWN"]["kinova_joint_2"][2] = 0.93265
        samples["STANDING_DOWN"]["kinova_joint_3"][1] = 5.6724
        samples["STANDING_UP"]["kinova_joint_4"][3] = 41.0
        failures = replay(MODEL, [{"event": "summary", "state_joint_extrema": samples}])
        self.assertEqual({(item["state"], item["joint"], item["limit"]) for item in failures}, {
            ("STANDING_DOWN", "kinova_joint_2", "velocity_max"),
            ("STANDING_DOWN", "kinova_joint_3", "position_max"),
            ("STANDING_UP", "kinova_joint_4", "effort_max"),
        })

    def test_missing_and_invalid_actuator_measurements_fail(self):
        samples = copy.deepcopy(SAFE)
        del samples["ACTIVE"]["kinova_joint_4"]
        samples["STANDING_UP"]["kinova_joint_2"][1] = float("nan")
        failures = evaluate(arm_limits(MODEL), samples, [("INIT", "kinova_joint_1")])
        self.assertEqual(len(failures), 3)

    def test_only_a_verified_clock_reset_can_intentionally_end_before_stand_down(self):
        samples = copy.deepcopy(SAFE)
        del samples["STANDING_DOWN"]
        summary = {"event": "summary", "state_joint_extrema": samples}
        reset = {"event": "clock_reset", "controller_states": {"wolf_controller": "active"},
                 "last_controller_stamp": 30.0, "before_reset_stamp": 29.0, "last_controller_state": "ACTIVE"}
        self.assertEqual(len(replay(MODEL, [summary])), 4)
        self.assertEqual(len(replay(MODEL, [reset, summary])), 4)
        reset["controller_states"] = {}
        self.assertEqual(replay(MODEL, [reset, summary]), [])

    def test_fault_replay_requires_all_four_zero_efforts(self):
        samples = copy.deepcopy(SAFE)
        del samples["STANDING_DOWN"]
        summary = {"event": "summary", "state_joint_extrema": samples}
        attempts = (
            {"event": "coupled_policy_dropout", "state": "IDLE"},
            {"event": "missed_touchdown_fault", "idle": True},
        )
        for fault in attempts:
            with self.subTest(fault=fault["event"]):
                self.assertEqual(len(replay(MODEL, [fault, summary])), 4)
                fault["commanded_arm_efforts"] = dict.fromkeys(ARM_JOINTS, 0.0)
                self.assertEqual(replay(MODEL, [fault, summary]), [])

    def test_requested_park_requires_four_joint_extrema(self):
        samples = copy.deepcopy(SAFE)
        del samples["PARKED"]
        self.assertEqual(evaluate(arm_limits(MODEL), samples), [])
        failures = evaluate(arm_limits(MODEL), samples, require_park=True)
        self.assertEqual({failure["joint"] for failure in failures}, set(ARM_JOINTS))



if __name__ == "__main__":
    unittest.main()
