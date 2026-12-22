import math
import os
import unittest
from unittest.mock import patch

from control_runtime import (normalize_joint_state, JOINT_NAMES,
                             MOCK_STATE_TOPIC, REAL_STATE_TOPIC,
                             state_topic_from_environment)


class JointStateContractTest(unittest.TestCase):
    def make(self, names=JOINT_NAMES, positions=(0.1, 0.2, 0.08, 0.4),
             velocities=(), efforts=(), stamp_s=12.0, received_s=20.0):
        return normalize_joint_state(names, positions, velocities, efforts,
                                     stamp_s=stamp_s, received_s=received_s)

    def test_alias_order_and_units(self):
        state = self.make(("joint_a4", "joint2", "J3", "J1"),
                          (0.4, 0.2, 0.08, 0.1), (4., 2., 3., 1.))
        self.assertEqual(state.names, JOINT_NAMES)
        self.assertEqual(state.positions, (0.1, 0.2, 0.08, 0.4))
        self.assertEqual(state.velocities, (1., 2., 3., 4.))
        self.assertEqual(state.efforts, ())
        self.assertEqual(state.received_s, 20.0)

    def test_invalid_frames(self):
        cases = [
            {"names": ("J1", "joint_a1", "J3", "J4")},
            {"names": ("J1", "J1", "J3", "J4")},
            {"positions": (1., 2.)},
            {"positions": (0., math.nan, 0., 0.)},
            {"velocities": (1.,)},
            {"efforts": (0., 0., math.inf, 0.)},
            {"stamp_s": math.nan},
            {"received_s": -1},
        ]
        for case in cases:
            with self.subTest(case=case), self.assertRaises(ValueError):
                self.make(**case)

    def test_zero_stamp_not_invented(self):
        self.assertEqual(self.make(stamp_s=0).stamp_s, 0)

    def test_extra_joint(self):
        state = self.make((*JOINT_NAMES, "gripper"), (1., 2., 0.05, 4., 5.))
        self.assertEqual(state.positions, (1., 2., 0.05, 4.))

    def test_default_and_mock_topic_differ(self):
        with patch.dict(os.environ, {}, clear=True):
            self.assertEqual(state_topic_from_environment(), REAL_STATE_TOPIC)
        with patch.dict(os.environ, {"COMAU_MOCK_TELEMETRY": "1"}):
            self.assertEqual(state_topic_from_environment(), MOCK_STATE_TOPIC)


if __name__ == "__main__":
    unittest.main()
