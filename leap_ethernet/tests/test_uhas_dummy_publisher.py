"""Check the two-vector dummy layout without ROS or hardware."""

import importlib.util
from pathlib import Path
import sys
import types
import unittest
from unittest.mock import Mock, patch

import numpy as np


class DummyTests(unittest.TestCase):
    """Keep the editable routine compatible with its two-vector launch mode."""

    def test_explicit_basis_and_each_finger_pose_match_the_21_value_layout(self):
        """Configure the basis and curl only the requested finger slots.

        Returns:
            None. Routine targets retain wrist zeros and the expected curl/lateral slots.
        """
        hand = Mock(n_vectors=2)
        hand.get_uhas.side_effect = [(np.zeros((5, 2)), np.zeros(5)),
                                     (np.ones((5, 2)), np.ones(5))]
        ros = Mock()
        ros.get_param.side_effect = lambda name, default: default
        modules = {"rospy": ros, "std_msgs.msg": types.SimpleNamespace(Float64MultiArray=Mock()),
                   "uhas": types.SimpleNamespace(UHAS=Mock(return_value=hand))}
        path = Path(__file__).resolve().parents[1] / "scripts/uhas_dummy_publisher.py"
        spec = importlib.util.spec_from_file_location("dummy_under_test", path)
        module = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules, modules):
            spec.loader.exec_module(module)
            dummy = module.UHASDummyPublisher()
        np.testing.assert_allclose(hand.set_vectors.call_args.args[0], np.deg2rad([0, 90]))
        hand.set_joint_order.assert_called_once_with(module.JOINT_NAMES)
        self.assertEqual(dummy.open_action.shape, (21,))
        for slots in ((3,), (2,), (0, 1), (4,)):
            expected = np.zeros(21)
            for slot in slots:
                expected[6 + 2 * slot:8 + 2 * slot] = 1
                expected[16 + slot] = 1
            np.testing.assert_array_equal(dummy._finger_pose(slots), expected)
        # Building the real routine previously failed on the lateral indices.
        steps = dummy._build_routine()[0]
        self.assertGreater(len(steps), 10)
        self.assertEqual(dummy._routine_steps()[0].name, "initial_open")


if __name__ == "__main__":
    unittest.main()
