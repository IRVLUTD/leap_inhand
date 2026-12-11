"""Check decoder layouts and startup motion without ROS or hardware."""

import importlib.util
from pathlib import Path
import sys
import types
import unittest
from unittest.mock import Mock, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))


def message(**kwargs):
    """Construct a stand-in ROS message.

    Args:
        **kwargs: Message fields.

    Returns:
        An object exposing the supplied fields.
    """
    return types.SimpleNamespace(**kwargs)


def twist_message():
    """Construct a writable stand-in TwistStamped.

    Returns:
        An object with header, linear and angular fields.
    """
    return message(header=message(), twist=message(linear=message(), angular=message()))


def controller_for(vectors=None, reference="open", mode="uhas"):
    """Load the actual controller with mocked ROS I/O and background threads.

    Args:
        vectors: Decoder latitudes, or the default two-vector layout.
        reference: Decoder anchor.
        mode: UHAS decoding or direct joint input.

    Returns:
        The initialized controller, mocked ROS module, and mocked hand decoder.
    """
    vectors = [0.0, 90.0] if vectors is None else vectors
    ros, hand = Mock(), Mock()
    ros.Publisher.side_effect = [Mock(), Mock()]
    params = {"~vector_phis_deg": vectors, "~reference": reference, "~input_mode": mode}
    ros.get_param.side_effect = lambda key, default: params.get(key, default)
    hand.get_cmd.return_value = [0.0] * 16
    hand.q_open.return_value = np.zeros(16)
    hand.get_joint_order.return_value = ["joint_%d" % i for i in range(16)]
    modules = {
        "rospy": ros,
        "uhas": message(UHAS=Mock(return_value=hand)) if mode in ("uhas", "relative") else None,
        "geometry_msgs.msg": message(TransformStamped=message, TwistStamped=twist_message),
        "sensor_msgs.msg": message(JointState=message),
        "std_msgs.msg": message(Float64MultiArray=message, Header=message, String=message),
        "tf2_ros": None,
        "tf2_py": None,
        "tf2_msgs.msg": message(TFMessage=message),
    }
    path = Path(__file__).resolve().parents[1] / "scripts" / "fetch_leap_controller.py"
    spec = importlib.util.spec_from_file_location("controller_under_test", path)
    module = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, modules):
        spec.loader.exec_module(module)
    cls = module.FetchLeapController
    with patch.dict(sys.modules, modules), patch.object(cls, "_publish_sphere_frame"), patch.object(module.threading, "Thread"):
        controller = cls()
    return controller, ros, hand


class ControllerTests(unittest.TestCase):
    """Exercise decoder input, measured-pose startup and recovery."""

    def test_layout_validation_and_decoding(self):
        """Decode both layouts and reject packets for the other basis.

        Returns:
            None. Constructor configuration and decoded fields are checked.
        """
        for vectors in ([0.0, 90.0], [0.0, 45.0, 90.0]):
            with self.subTest(vectors=vectors):
                reference = "open" if len(vectors) == 2 else "sphere"
                controller, ros, hand = controller_for(vectors, reference)
                self.assertEqual(controller.reference, reference)
                self.assertEqual(hand.set_encompassing_ref.call_count, int(reference == "open"))
                self.assertEqual(hand.set_lateral_ref.call_count, int(reference == "open"))
                np.testing.assert_allclose(hand.set_vectors.call_args.args[0], np.deg2rad(vectors))
                expected_size = 6 + 5 * len(vectors) + 5
                controller._input_callback(message(data=[0.0] * (26 if expected_size == 21 else 21)))
                self.assertIsNone(controller._pending)
                ros.logwarn_throttle.assert_called_once()
                controller._state_callback(message(name=["joint_%d" % i for i in range(16)], position=[0.0] * 16))
                values = [0.0] * 6 + [i / 100.0 for i in range(expected_size - 6)]
                controller._input_callback(message(data=values))
                controller.twist_pub.publish.side_effect = lambda _: controller._stop.set()
                controller._process_loop()
                hand.get_cmd.assert_called_once()
                end = 6 + 5 * len(vectors)
                np.testing.assert_array_equal(hand.get_cmd.call_args.args[0], np.array(values[6:end]).reshape(5, len(vectors)))
                np.testing.assert_array_equal(hand.get_cmd.call_args.kwargs["laterals"], values[end:])
                twist = controller.twist_pub.publish.call_args.args[0]
                self.assertEqual([twist.twist.linear.x, twist.twist.linear.y, twist.twist.linear.z], [0.0] * 3)
                self.assertEqual([twist.twist.angular.x, twist.twist.angular.y, twist.twist.angular.z], [0.0] * 3)

    def test_startup_begins_at_feedback_and_limits_every_joint_until_caught_up(self):
        """Bound startup speed and restore full tracking only after convergence.

        Returns:
            None. A one-radian mismatch cannot become an initial position jump.
        """
        controller, _, _ = controller_for()
        measured, target = np.full(16, 0.4), np.full(16, -0.6)
        controller._hand_state = (measured, 10.0)
        previous = np.asarray(controller._ramp_hand(target, 10.0))
        np.testing.assert_array_equal(previous, measured)
        controller._stale = False
        for i in range(1, 101):
            now = 10.0 + i * 0.05
            controller._hand_state = (previous, now)
            command = np.asarray(controller._ramp_hand(target, now))
            self.assertLessEqual(float(np.max(np.abs(command - previous))), 0.3 * 0.05 + 1e-12)
            previous = command
        self.assertFalse(controller._startup_active)
        np.testing.assert_allclose(previous, target)
        # Once aligned, the native hybrid command passes through unchanged.
        np.testing.assert_array_equal(controller._ramp_hand(target + 0.1, 15.05), target + 0.1)

    def test_moving_targets_and_delayed_callbacks_stay_bounded(self):
        """Chase a changed live target without spending a long pause as a jump.

        Returns:
            None. Both direction changes and delayed callbacks retain the bound.
        """
        controller, _, _ = controller_for()
        controller._hand_state = ([0.0] * 16, 1.0)
        controller._ramp_hand([1.0] * 16, 1.0)
        controller._stale = False
        controller._hand_state = ([0.0] * 16, 1.05)
        first = np.asarray(controller._ramp_hand([1.0] * 16, 1.05))
        controller._hand_state = (first, 1.10)
        changed = np.asarray(controller._ramp_hand([-1.0] * 16, 1.10))
        self.assertLessEqual(float(np.max(np.abs(changed - first))), 0.3 * 0.05 + 1e-12)
        controller._hand_state = (changed, 30.0)
        delayed = np.asarray(controller._ramp_hand([1.0] * 16, 30.0))
        self.assertLessEqual(float(np.max(np.abs(delayed - changed))), 0.3 * controller.input_timeout + 1e-12)

    def test_missing_feedback_waits_and_timeout_reanchors_to_measurement(self):
        """Require current feedback, including after a held hand was repositioned.

        Returns:
            None. No target is produced from missing or stale feedback.
        """
        controller, _, _ = controller_for()
        self.assertIsNone(controller._ramp_hand([1.0] * 16, 10.0))
        controller._hand_state = ([0.5] * 16, 1.0)
        self.assertIsNone(controller._ramp_hand([1.0] * 16, 10.0))
        controller._hand_state = ([0.5] * 16, 10.0)
        np.testing.assert_array_equal(controller._ramp_hand([1.0] * 16, 10.0), [0.5] * 16)
        controller._stale = False
        controller._startup_active = False
        controller._stale = True  # Watchdog timed out; measured hand changed while held.
        controller._hand_state = ([-0.2] * 16, 20.0)
        np.testing.assert_array_equal(controller._ramp_hand([1.0] * 16, 20.0), [-0.2] * 16)
        self.assertTrue(controller._startup_active)

    def test_ramp_waits_for_measured_alignment_and_restarts_if_feedback_is_lost(self):
        """Do not leave startup just because the commanded target arrived.

        Returns:
            None. Feedback must catch up and remain fresh throughout startup.
        """
        controller, _, _ = controller_for()
        controller._hand_state = ([0.0] * 16, 1.0)
        controller._ramp_hand([0.2] * 16, 1.0)
        controller._stale = False
        for i in range(1, 21):
            now = 1.0 + i * 0.05
            controller._hand_state = ([0.0] * 16, now)
            controller._ramp_hand([0.2] * 16, now)
        self.assertTrue(controller._startup_active)
        self.assertIsNone(controller._ramp_hand([0.2] * 16, 3.0))
        controller._hand_state = ([0.15] * 16, 3.1)
        np.testing.assert_array_equal(controller._ramp_hand([0.2] * 16, 3.1), [0.15] * 16)
        controller._hand_state = ([0.15] * 16, 3.3)
        controller._ramp_hand([0.2] * 16, 3.3)
        self.assertFalse(controller._startup_active)

    def test_sequence_startup_targets_keep_the_existing_player_ramp(self):
        """Leave explicit joint-space sequence startup under the player's control.

        Returns:
            None. Named startup targets are preserved and do not start a second ramp.
        """
        controller, _, hand = controller_for()
        controller._startup_callback(message(name=["joint_%d" % i for i in range(16)], position=[0.4] * 16))
        controller.twist_pub.publish.side_effect = lambda _: controller._stop.set()
        controller._process_loop()
        hand.get_cmd.assert_not_called()
        np.testing.assert_array_equal(controller.leap_pub.publish.call_args.args[0].position, [0.4] * 16)
        self.assertFalse(controller._startup_active)

    def test_worker_publishes_measured_pose_before_the_decoded_live_target(self):
        """Exercise the real worker with a large initial pose mismatch.

        Returns:
            None. The first published finger command equals measured positions.
        """
        controller, _, hand = controller_for()
        hand.get_cmd.return_value = [1.0] * 16
        controller._state_callback(message(name=["joint_%d" % i for i in range(16)], position=[0.25] * 16))
        controller._input_callback(message(data=[0.0] * 21))
        controller.twist_pub.publish.side_effect = lambda _: controller._stop.set()
        controller._process_loop()
        np.testing.assert_array_equal(controller.leap_pub.publish.call_args.args[0].position, [0.25] * 16)

    def test_direct_targets_reorder_names_ramp_then_pass_through_without_uhas(self):
        """Exercise the direct subscriber and worker with no UHAS import available.

        Returns:
            None. Motor order, initial measured pose and final exact targets match.
        """
        controller, ros, hand = controller_for(mode="joints")
        self.assertIsNone(controller.hand)
        self.assertEqual(controller.input_topic, "/leap_hand/target_joints")
        hand.get_cmd.assert_not_called()
        self.assertFalse(hasattr(controller, "startup_sub"))
        callback = ros.Subscriber.call_args_list[1].args[2]
        names = ["joint_%d" % i for i in range(16)]
        target = [i / 10.0 for i in range(16)]
        controller._state_callback(message(name=names, position=[0.25] * 16))
        callback(message(name=names[::-1], position=target[::-1]))
        controller.twist_pub.publish.side_effect = lambda _: controller._stop.set()
        controller._process_loop()
        np.testing.assert_array_equal(controller.leap_pub.publish.call_args.args[0].position, [0.25] * 16)
        controller._stop.clear()
        controller._startup_active = False
        callback(message(name=names[::-1], position=target[::-1]))
        controller._process_loop()
        output = controller.leap_pub.publish.call_args.args[0]
        self.assertEqual(output.name, names)
        self.assertEqual(output.position, target)
        twist = controller.twist_pub.publish.call_args.args[0].twist
        self.assertEqual([twist.linear.x, twist.linear.y, twist.linear.z,
                          twist.angular.x, twist.angular.y, twist.angular.z], [0.] * 6)
        hand.get_cmd.assert_not_called()

    def test_direct_rejects_missing_duplicate_unknown_and_nonfinite_targets(self):
        """Keep malformed named commands out of the worker.

        Returns:
            None. Invalid input cannot replace pending work.
        """
        controller, ros, _ = controller_for(mode="joints")
        callback = ros.Subscriber.call_args_list[1].args[2]
        names = ["joint_%d" % i for i in range(16)]
        for bad_names, positions in (([], [0.] * 16), (names[:-1] + [names[0]], [0.] * 16),
                                     (names[:-1] + ["unknown"], [0.] * 16),
                                     (names, [float("nan")] * 16), (names, [0.] * 15)):
            callback(message(name=bad_names, position=positions))
            self.assertIsNone(controller._pending)

    def test_both_modes_watchdog_hold_feedback_and_restart_ramp(self):
        """Check shared timeout holds and measured feedback on recovery.

        Returns:
            None. Both input modes stop wrist motion and restart from fresh joints.
        """
        for mode in ("uhas", "joints", "relative"):
            controller, _, _ = controller_for(mode=mode)
            controller._last_command_time = 1.0
            controller._stale = False
            controller._startup_active = False
            controller._hand_state = ([0.4] * 16, 1.9)
            # Functions retain their globals even though the test module is unregistered.
            with patch.dict(controller._watchdog_loop.__func__.__globals__, {"monotonic": lambda: 2.0}), \
                    patch.object(controller._stop, "wait", side_effect=[False, True]):
                controller._watchdog_loop()
            self.assertTrue(controller._stale)
            self.assertEqual(controller.leap_pub.publish.call_args.args[0].position, [0.4] * 16)
            controller.twist_pub.publish.assert_called_once()
            controller._hand_state = ([-0.2] * 16, 2.1)
            self.assertEqual(controller._ramp_hand([1.] * 16, 2.1), [-0.2] * 16)
            self.assertTrue(controller._startup_active)


if __name__ == "__main__":
    unittest.main()
