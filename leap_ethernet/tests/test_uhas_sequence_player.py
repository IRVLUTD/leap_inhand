"""Offline regression checks for sequence conversion and ROS playback boundaries."""

import json
import importlib.util
import tempfile
import sys
import threading
import types
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import uhas_sequence_player as player


class LinearHand:
    """Provide a reversible mapping without requiring the UHAS package."""

    def get_uhas(self, q):
        return np.asarray(q[:15]).reshape(5, 3), np.array([q[15], 0, 0, 0, 0])

    def get_cmd(self, encompassing, laterals):
        return np.r_[encompassing.reshape(-1), laterals[0]]


class SequenceTests(unittest.TestCase):
    def test_recording_hand_sets_its_basis_instead_of_using_library_defaults(self):
        """Select the recording basis even when UHAS defaults to two vectors.

        Returns:
            None. The hand receives the explicit three-vector basis and motor order.
        """
        hand = Mock(n_vectors=2)
        with patch.dict(sys.modules, {"uhas": types.SimpleNamespace(UHAS=Mock(return_value=hand))}):
            self.assertIs(player.make_hand(), hand)
        np.testing.assert_allclose(hand.set_vectors.call_args.args[0], np.deg2rad([0, 45, 90]))
        hand.set_joint_order.assert_called_once_with(player.JOINT_NAMES)

    def test_arrival_report_identifies_joint_and_tracking_error(self):
        target = np.zeros(16)
        measured = target.copy()
        measured[13] = .0506214
        report = player.startup_error_report(measured, target, .05)
        self.assertIn('worst joint_13', report)
        self.assertIn('measured 0.0506, target 0.0000', report)
        self.assertIn('joints outside tolerance (rad): joint_13=0.0506', report)
        self.assertIn('joints outside tolerance (rad): none',
                      player.startup_error_report(measured, target, .1))

    def test_startup_duration_bounds_joint_speed(self):
        measured = np.full(16, -0.0506214)
        target = np.ones(16)
        duration = player.startup_duration(measured, target, 3., .3)
        self.assertGreater(duration, 3.)
        self.assertLessEqual(np.pi / 2 * np.max(np.abs(target - measured)) / duration, .3)
        self.assertEqual(player.startup_duration(target, target, 3., .3), 3.)

    def test_export_reorders_named_joints_and_preserves_original(self):
        with tempfile.TemporaryDirectory() as directory:
            source, dest = Path(directory) / "source.npz", Path(directory) / "out.npz"
            names = list(reversed(player.JOINT_NAMES)) + ["torso_lift_joint"]
            command = np.tile(np.arange(17), (2, 1)).astype(float)
            np.savez(source, joint_names=names, joint_command=command,
                     time_s=[0.0, 0.02], uhas_action=np.zeros((2, 15)))
            original = source.read_bytes()
            player.export_sequence(source, dest, LinearHand())
            _, actions = player.load_sequence(dest, LinearHand())
            np.testing.assert_array_equal(actions[:, :6], 0)
            np.testing.assert_array_equal(actions[0, 6:21], np.arange(15, 0, -1))
            with np.load(dest, allow_pickle=False) as z:
                np.testing.assert_array_equal(z['joint_command'], command)
                self.assertEqual(json.loads(z['controller_meta_json'].item())['format'], player.FORMAT)
            self.assertEqual(source.read_bytes(), original)
            with self.assertRaises(FileExistsError):
                player.export_sequence(source, dest, LinearHand())

    def test_bad_timing_and_wrist_motion_are_rejected(self):
        for times in (np.array([0., 0.]), np.array([1., 2.]), np.array([0., np.nan])):
            with self.assertRaises(ValueError):
                player.validate_arrays(times, np.zeros((2, 26)), np.zeros((2, 16)))
        actions = np.zeros((2, 26))
        actions[0, 0] = 0.1
        with self.assertRaises(ValueError):
            player.validate_arrays(np.array([0., .02]), actions, np.zeros((2, 16)))

    def test_decoder_mismatch_is_rejected(self):
        with self.assertRaisesRegex(ValueError, 'mismatch'):
            player.check_decode(LinearHand(), np.zeros((2, 26)), np.ones((2, 16)))

    def run_playback(self, stalled=False, tracking_offset=0., missing=False):
        sent, startup = [], []
        clock = [0.]
        callbacks, closed = [], []
        measured = np.full(16, -0.0506214)
        state = types.SimpleNamespace(name=list(reversed(player.JOINT_NAMES)),
                                      position=list(reversed(measured)))

        def publish_start(message):
            startup.append((clock[0], message.position))
            if not stalled:
                state.position = list(reversed(np.asarray(message.position) - tracking_offset))
            if not missing:
                callbacks[0](state)

        pubs = {
            '/test': types.SimpleNamespace(get_num_connections=lambda: 1,
                publish=lambda message: sent.append((clock[0], message.data))),
            '/startup': types.SimpleNamespace(get_num_connections=lambda: 1, publish=publish_start),
        }
        def subscribe(topic, message_type, callback, **kwargs):
            callbacks.append(callback)
            callback(state)
            return types.SimpleNamespace(unregister=lambda: closed.append(True))

        ros = types.SimpleNamespace(init_node=lambda _: None, Publisher=lambda topic, *a, **k: pubs[topic],
                                    Subscriber=subscribe, is_shutdown=lambda: False,
                                    loginfo=lambda *a: None)
        modules = {'rospy': ros,
                   'sensor_msgs.msg': types.SimpleNamespace(JointState=lambda **k: types.SimpleNamespace(**k)),
                   'std_msgs.msg': types.SimpleNamespace(Float64MultiArray=lambda **k: types.SimpleNamespace(**k))}
        args = types.SimpleNamespace(topic='/test', state_topic='/state', speed=.5,
                                     transition=1., rate=50., startup_topic='/startup',
                                     startup_speed=.3, startup_tolerance=.1, startup_timeout=.2)
        actions = np.zeros((2, 26))
        actions[:, 6:] = 1.
        with patch.dict('sys.modules', modules), \
                patch.object(player.time, 'monotonic', lambda: clock[0]), \
                patch.object(player.time, 'sleep', lambda seconds: clock.__setitem__(0, clock[0] + seconds)):
            if stalled or missing:
                diagnostic = 'no fresh joint feedback' if missing else 'worst joint_0: measured'
                with self.assertRaisesRegex(ValueError, diagnostic):
                    player.play_sequence(args, LinearHand(), np.array([0., .1]), actions)
            else:
                player.play_sequence(args, LinearHand(), np.array([0., .1]), actions)
        self.assertEqual(len(callbacks), 1)
        self.assertEqual(closed, [True])
        return sent, startup, measured, actions

    def test_startup_from_unrepresentable_feedback_then_playback(self):
        sent, startup, measured, actions = self.run_playback()
        np.testing.assert_array_equal(startup[0][1], measured)
        np.testing.assert_array_equal(startup[-1][1], np.ones(16))
        commands = np.array([q for _, q in startup])
        times = np.array([t for t, _ in startup])
        moving = np.diff(times) > 0
        velocities = np.diff(commands, axis=0)[moving] / np.diff(times)[moving, None]
        self.assertLessEqual(np.abs(velocities).max(), .3 + 1e-9)
        self.assertGreaterEqual(sent[0][0], startup[-1][0])
        np.testing.assert_array_equal(sent[0][1], actions[0])
        np.testing.assert_array_equal(sent[-1][1], actions[-1])
        np.testing.assert_array_equal(np.array([a for _, a in sent])[:, :6], 0)

    def test_stalled_hand_never_starts_recording(self):
        sent, _, _, _ = self.run_playback(stalled=True)
        self.assertEqual(sent, [])

    def test_observed_tracking_offset_allows_playback(self):
        sent, _, _, _ = self.run_playback(tracking_offset=.0818)
        self.assertTrue(sent)

    def test_missing_feedback_never_starts_recording(self):
        sent, _, _, _ = self.run_playback(missing=True)
        self.assertEqual(sent, [])


class ControllerStartupTests(unittest.TestCase):
    def test_startup_and_action_inputs_share_watchdog_processing(self):
        def message(**kwargs):
            return types.SimpleNamespace(**kwargs)

        def twist():
            return message(header=message(), twist=message(
                linear=message(), angular=message()))

        ros = message(Time=message(now=lambda: 123), logwarn_throttle=lambda *a: None)
        modules = {
            'rospy': ros,
            'geometry_msgs.msg': message(TransformStamped=object, TwistStamped=twist),
            'sensor_msgs.msg': message(JointState=message),
            'std_msgs.msg': message(Float64MultiArray=object, Header=message),
            'tf2_msgs.msg': message(TFMessage=object),
            'uhas': message(UHAS=object),
        }
        path = Path(player.__file__).with_name('fetch_leap_controller.py')
        spec = importlib.util.spec_from_file_location('controller_under_test', path)
        module = importlib.util.module_from_spec(spec)
        with patch.dict('sys.modules', modules):
            spec.loader.exec_module(module)
        for direct in (True, False):
            controller = module.FetchLeapController.__new__(module.FetchLeapController)
            controller._lock = threading.RLock()
            controller._stop, controller._work = threading.Event(), threading.Event()
            controller._pending = None
            controller._last_command_time = None
            controller.input_timeout = .25
            controller.input_mode = "uhas"
            controller.input_size = 26
            controller.n_vectors = 3
            controller._stale = False
            controller._startup_active = False
            controller.twist_frame = 'uhas_sphere'
            controller.max_linear_speed, controller.max_angular_speed = .4, 1.5
            controller.hand = LinearHand()
            joints, twists = [], []
            controller.leap_pub = message(publish=joints.append)

            def publish_twist(command):
                twists.append(command)
                controller._stop.set()

            controller.twist_pub = message(publish=publish_twist)
            if direct:
                expected = np.linspace(-.0506214, .5, 16)
                # Named feedback/commands need not arrive in motor order.
                controller._startup_callback(message(name=list(reversed(player.JOINT_NAMES)),
                    position=list(reversed(expected))))
            else:
                action = np.zeros(26)
                action[6:] = .25
                expected = np.full(16, .25)
                controller._input_callback(message(data=action))
            received = controller._pending[1]
            controller._process_loop()
            np.testing.assert_array_equal(joints[0].position, expected)
            self.assertEqual(controller._last_command_time, received)
            self.assertFalse(controller._stale)
            self.assertEqual(twists[0].twist.linear.x, 0)
            self.assertEqual(twists[0].twist.angular.z, 0)


if __name__ == '__main__':
    unittest.main()
