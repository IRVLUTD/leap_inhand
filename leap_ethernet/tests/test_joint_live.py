"""Verify the standalone Fetch receiver without ROS or hardware."""

import contextlib
import io
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import types
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import joint_live_receiver as receiver


def packet():
    """Build a protocol-v1 response independently of the laptop implementation.

    Returns:
        A valid holding packet with canonical joint names and request nonce.
    """
    return {"v": 1, "layout": "named_joint_positions", "target": "leap_right",
            "units": "rad", "joint_names": receiver.JOINT_NAMES,
            "nonce": "request", "state": "holding", "engagement": None,
            "seq": None, "age_s": None, "positions": None,
            "reason": "operator stopped", "synthetic": False}


class TransportTests(unittest.TestCase):
    """Check parsing, publication preconditions and engagement boundaries."""

    def test_valid_response_preserves_positions_and_checks_tracking_age(self):
        """Accept a protocol-v1 target while rejecting its expired counterpart.

        Returns:
            None. Fresh targets retain exact values; old targets cannot pass validation.
        """
        response = dict(packet(), state="engaged", engagement="fresh", age_s=.1,
                        positions=[i / 100. for i in range(16)])
        for max_age, accepted in ((.4, True), (.05, False)):
            with patch.object(receiver.uuid, "uuid4", return_value=types.SimpleNamespace(hex="request")), \
                    patch.object(receiver.time, "monotonic", side_effect=[1., 1.01]), \
                    patch.object(receiver, "urlopen", return_value=io.BytesIO(json.dumps(response).encode())):
                if accepted:
                    result = receiver.poll_state("http://unused", max_age, .15)
                    self.assertEqual(result["positions"], response["positions"])
                else:
                    with self.assertRaisesRegex(ValueError, "too old"):
                        receiver.poll_state("http://unused", max_age, .15)

    def test_receiver_runs_alone_without_package(self):
        """Run a copied receiver with the isolated Python standard library.

        Returns:
            None. Validation and CLI work with no relay, ROS or UHAS.
        """
        with tempfile.TemporaryDirectory() as directory:
            script = Path(directory) / "joint_live_receiver.py"
            shutil.copyfile(receiver.__file__, script)
            code = """import runpy, sys
module = runpy.run_path(sys.argv[1])
q = [i / 100.0 for i in range(16)]
assert module['validated_positions'](q[::-1], module['JOINT_NAMES'][::-1]) == q
module['main'](['--help'])
"""
            result = subprocess.run([sys.executable, "-I", "-c", code, str(script)],
                                    cwd=directory, capture_output=True, text=True, timeout=10)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("--send", result.stdout)

    def test_bad_positions_and_names_are_rejected(self):
        """Reject nonfinite, boolean, duplicate, missing and unknown fields.

        Returns:
            None. Invalid targets cannot pass named-position validation.
        """
        for positions in (None, [0.] * 15, [0.] * 17, [float('nan')] * 16,
                          [float('inf')] * 16, [True] * 16):
            with self.assertRaises(ValueError):
                receiver.validated_positions(positions, receiver.JOINT_NAMES)
        for names in (None, [], ["joint_0"] * 16,
                      receiver.JOINT_NAMES[:-1] + ["unknown"], [None] * 16):
            with self.assertRaises(ValueError):
                receiver.validated_positions([0.] * 16, names)

    def test_incompatible_protocol_and_wrong_nonce_are_rejected(self):
        """Refuse incompatible versions, units, targets and joint name orders.

        Returns:
            None. Only the explicit version-one joint contract is accepted.
        """
        for changes in ({"v": None}, {"v": 0}, {"v": 2},
                        {"units": "deg"}, {"target": "leap_left"},
                        {"joint_names": receiver.JOINT_NAMES[::-1]}, {"nonce": "wrong"}):
            response = dict(packet(), **changes)
            with patch.object(receiver.uuid, "uuid4", return_value=types.SimpleNamespace(hex="request")), \
                    patch.object(receiver, "urlopen", return_value=io.BytesIO(json.dumps(response).encode())):
                with self.assertRaisesRegex(ValueError, "incompatible"):
                    receiver.poll_state("http://unused", .4, .15)

    def test_ros_output_uses_named_joint_state(self):
        """Publish exact positions on the guarded direct input topic.

        Returns:
            None. No action decoding or low-level driver publication occurs.
        """
        holding = {"state": "holding"}
        engaged = {"state": "engaged", "engagement": "fresh-e", "synthetic": False,
                   "age_s": 0., "positions": [i / 100. for i in range(16)]}
        ticks, published = iter([False, False, True]), []
        publisher = Mock()
        publisher.get_num_connections.return_value = 1
        publisher.publish.side_effect = published.append
        message = lambda **kw: types.SimpleNamespace(**kw)
        ros = types.SimpleNamespace(init_node=Mock(), is_shutdown=lambda: next(ticks),
                                    Publisher=Mock(return_value=publisher))
        with patch.dict("sys.modules", {"rospy": ros,
                         "sensor_msgs.msg": types.SimpleNamespace(JointState=message)}), \
                patch.object(receiver, "poll_state", side_effect=[holding, engaged]), \
                patch.object(receiver.time, "sleep"), contextlib.redirect_stdout(io.StringIO()):
            receiver.main(["--send"])
        ros.Publisher.assert_called_once_with("/leap_hand/target_joints", message, queue_size=1)
        self.assertEqual(len(published), 1)
        self.assertEqual(published[0].name, receiver.JOINT_NAMES)
        self.assertEqual(published[0].position, engaged["positions"])

    def test_send_blocks_synthetic_and_missing_controller(self):
        """Stop publication when the source or ROS connection is unsuitable.

        Returns:
            None. Both failures block the current engagement.
        """
        for synthetic, connections in ((True, 1), (False, 0)):
            holding = {"state": "holding"}
            engaged = {"state": "engaged", "engagement": "fresh", "synthetic": synthetic,
                       "age_s": 0., "positions": [0.] * 16}
            ticks = iter([False, False, True])
            publisher = Mock()
            publisher.get_num_connections.return_value = connections
            message = lambda **kw: types.SimpleNamespace(**kw)
            ros = types.SimpleNamespace(init_node=Mock(), is_shutdown=lambda: next(ticks),
                                        Publisher=Mock(return_value=publisher))
            with patch.dict("sys.modules", {"rospy": ros,
                             "sensor_msgs.msg": types.SimpleNamespace(JointState=message)}), \
                    patch.object(receiver, "poll_state", side_effect=[holding, engaged]), \
                    patch.object(receiver.time, "sleep"), contextlib.redirect_stdout(io.StringIO()):
                receiver.main(["--send"])
            publisher.publish.assert_not_called()

    def test_round_trip_time_and_invalid_positions_prevent_acceptance(self):
        """Include request time in freshness and reject invalid engaged payloads.

        Returns:
            None. Delays and nonfinite commands cannot pass packet validation.
        """
        for age, elapsed, positions in ((.3, .11, [0.] * 16),
                                        (0., .01, [float("nan")] * 16),
                                        (0., .16, [0.] * 16)):
            response = dict(packet(), state="engaged", engagement="fresh",
                            age_s=age, positions=positions)
            with patch.object(receiver.uuid, "uuid4", return_value=types.SimpleNamespace(hex="request")), \
                    patch.object(receiver.time, "monotonic", side_effect=[1., 1. + elapsed]), \
                    patch.object(receiver, "urlopen", return_value=io.BytesIO(json.dumps(response).encode())):
                with self.assertRaises(ValueError):
                    receiver.poll_state("http://unused", .4, .15)

    def test_receiver_age_option_reaches_poll_validation(self):
        """Apply matching default and custom receiver freshness allowances.

        Returns:
            None. The CLI passes the requested limit into packet validation.
        """
        for args, expected in (([], .8), (["--max-age", "1.2"], 1.2)):
            with patch.object(receiver, "poll_state", side_effect=KeyboardInterrupt) as poll, \
                    contextlib.redirect_stdout(io.StringIO()):
                receiver.main(args)
            self.assertEqual(poll.call_args.args[1], expected)

    def test_receiver_restart_blocks_existing_engagement(self):
        """A restarted receiver must wait for a new e, including dry-run to send.

        Returns:
            None.
        """
        gate = receiver.EngagementGate()
        packet = {"state": "engaged", "engagement": "before-startup"}
        self.assertFalse(gate.accept(packet))
        self.assertFalse(gate.accept(packet))
        packet["engagement"] = "fresh-e"
        self.assertTrue(gate.accept(packet))
        gate.hold("tunnel interrupted")
        self.assertFalse(gate.accept(packet))
        packet["engagement"] = "another-e"
        self.assertTrue(gate.accept(packet))
        self.assertFalse(gate.accept({"state": "holding"}))
        self.assertFalse(gate.accept(packet))



if __name__ == "__main__":
    unittest.main()
