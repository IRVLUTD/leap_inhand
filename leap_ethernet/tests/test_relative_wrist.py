"""Verify relative Cartesian control without ROS or robot motion."""
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from relative_wrist_servo import RelativeWristServo, TransformCache, rotation
from test_fetch_leap_controller import controller_for, message


class RelativeTests(unittest.TestCase):
    def test_anchor_mapping_and_position_hold(self):
        servo = RelativeWristServo()
        measured = np.eye(4)
        measured[:3, :3] = rotation([0, 0, np.pi/2])
        measured[:3, 3] = [1, 2, 3]
        wrist = dict(xyz=[.1, 0, 0], rpy=[0, 0, 0])
        velocity = servo.velocity('a', wrist, measured, 1, 1)
        np.testing.assert_allclose(velocity, [0, .1, 0, 0, 0, 0], atol=1e-12)
        reached = measured.copy()
        reached[1, 3] += .1
        np.testing.assert_allclose(servo.velocity('a', wrist, reached, 1, 1), np.zeros(6), atol=1e-12)
        # Repeated targets stay at zero; no integration or joystick drift.
        np.testing.assert_allclose(servo.velocity('a', wrist, reached, 1, 1), np.zeros(6), atol=1e-12)
        np.testing.assert_allclose(servo.velocity('b', dict(xyz=[0]*3, rpy=[0]*3), reached, 1, 1), np.zeros(6), atol=1e-12)

    def test_all_sphere_axes_map_without_manual_sign_changes(self):
        expected_axes = np.eye(3)
        for axis, expected in enumerate(expected_axes):
            xyz = np.eye(3)[axis] * .1
            expected = np.asarray(expected) * .1
            servo = RelativeWristServo()
            v = servo.velocity('a', dict(xyz=xyz, rpy=[0]*3), np.eye(4), 1, 1)
            np.testing.assert_allclose(v[:3], expected, atol=1e-12)
            v = servo.velocity('a', dict(xyz=[0]*3, rpy=xyz), np.eye(4), 1, 1)
            np.testing.assert_allclose(v[3:], expected, atol=1e-12)

    def test_sphere_axes_stay_fixed_at_engagement(self):
        servo = RelativeWristServo()
        measured = np.eye(4)
        measured[:3, :3] = rotation([.5, -.2, 1.])
        anchor_rotation = measured[:3, :3].copy()
        sample = dict(xyz=[.1, .2, .3], rpy=[0]*3)
        expected = list(anchor_rotation @ sample['xyz']) + [0]*3
        np.testing.assert_allclose(servo.velocity('a', sample, measured, 1, 1), expected)
        measured[:3, :3] = rotation([-.5, .3, -1.])
        changed = servo.velocity('a', sample, measured, 1, 1)
        np.testing.assert_allclose(changed[:3], expected[:3])
        self.assertGreater(np.linalg.norm(changed[3:]), 0.)

    def test_combined_rpy_reaches_orientation_and_holds(self):
        servo = RelativeWristServo()
        measured = np.eye(4)
        measured[:3, :3] = rotation([.2, -.3, .4])
        anchor = measured.copy()
        target = dict(xyz=[.1, -.2, .05], rpy=[.3, -.4, .5])
        v = servo.velocity('a', target, measured, 1, 2)
        self.assertGreater(np.linalg.norm(v[3:]), 0.)
        measured[:3, :3] = anchor[:3, :3] @ rotation(target['rpy'])
        measured[:3, 3] = anchor[:3, :3] @ target['xyz']
        np.testing.assert_allclose(servo.velocity('a', target, measured, 1, 2), np.zeros(6), atol=1e-12)
        np.testing.assert_allclose(servo.velocity('a', target, measured, 1, 2), np.zeros(6), atol=1e-12)
        zero = dict(xyz=[0]*3, rpy=[0]*3)
        np.testing.assert_allclose(servo.velocity('b', zero, measured, 1, 2), np.zeros(6), atol=1e-12)

    def test_rotation_wrap_and_half_turn(self):
        for angle, expected in [(2*np.pi-.1, -.1), (np.pi, np.pi)]:
            servo = RelativeWristServo()
            v = servo.velocity('a', dict(xyz=[0]*3, rpy=[0, 0, angle]), np.eye(4), 1, 1)
            self.assertAlmostEqual(v[5], expected)

    def test_relative_rotation_about_sphere_shifts_wrist_velocity(self):
        controller, ros, _ = controller_for(mode='relative')
        ros.Time.now.return_value.to_sec.return_value = 10.
        controller.tf_buffer.update(message(transforms=[
            tf_edge('torso_lift_link', 'uhas_sphere', stamp=9.99),
            tf_edge('torso_lift_link', 'wrist_roll_link', (1, 0, 0), stamp=9.99)]))
        v = controller._relative_velocity(('a', dict(xyz=[0]*3, rpy=[0, 0, .2])))
        np.testing.assert_allclose(v, [0, .2, 0, 0, 0, .2], atol=1e-12)
        # Use capped angular velocity in the point shift, too.
        v = controller._relative_velocity(('a', dict(xyz=[0]*3, rpy=[0, 0, 2.])))
        np.testing.assert_allclose(v, [0, 1.5, 0, 0, 0, 1.5], atol=1e-12)

    def test_relative_worker_clamps_and_stops_when_wrist_missing(self):
        controller, _, _ = controller_for(mode='relative')
        controller._startup_active = False
        controller._stale = False
        controller._relative_velocity = Mock(return_value=[10, 0, 0, 0, 0, 10])
        packet = dict(state='engaged', engagement='a', synthetic=False,
                      joint_names=['joint_%d' % i for i in range(16)], positions=[0]*16,
                      wrist=dict(frame='sphere_relative', xyz=[1, 0, 0], rpy=[0]*3))
        controller._relative_callback(message(data=json.dumps(packet)))
        controller.twist_pub.publish.side_effect = lambda _: controller._stop.set()
        controller._process_loop()
        twist = controller.twist_pub.publish.call_args.args[0]
        self.assertEqual(twist.header.frame_id, 'torso_lift_link')
        self.assertEqual(twist.twist.linear.x, .4)
        self.assertEqual(twist.twist.angular.z, 1.5)
        controller._stop.clear()
        controller._relative_velocity.side_effect = ValueError('missing TF')
        controller._relative_callback(message(data=json.dumps(packet)))
        controller._process_loop()
        twist = controller.twist_pub.publish.call_args.args[0].twist
        self.assertEqual([twist.linear.x, twist.linear.y, twist.linear.z,
                          twist.angular.x, twist.angular.y, twist.angular.z], [0]*6)
        self.assertEqual(controller.leap_pub.publish.call_count, 2)

    def test_missing_wrist_and_stale_tf_stop_arm(self):
        controller, ros, _ = controller_for(mode='relative')
        self.assertEqual(controller._relative_velocity(('a', None)), [0]*6)
        ros.Time.now.return_value.to_sec.return_value = 10.
        controller.tf_buffer.update(message(transforms=[tf_edge('torso_lift_link', 'uhas_sphere', stamp=9.)]))
        with self.assertRaisesRegex(ValueError, 'stale'):
            controller._relative_velocity(('a', dict(xyz=[0]*3, rpy=[0]*3)))

    def test_fresh_tf_feedback_reaches_target(self):
        controller, ros, _ = controller_for(mode='relative')
        ros.Time.now.return_value.to_sec.return_value = 10.
        edge = tf_edge('torso_lift_link', 'uhas_sphere', stamp=9.99)
        controller.tf_buffer.update(message(transforms=[
            tf_edge('torso_lift_link', 'wrist_roll_link', stamp=9.99)]))
        controller.tf_buffer.update(message(transforms=[edge]))
        sample = ('a', dict(xyz=[.1, 0, 0], rpy=[0]*3))
        np.testing.assert_allclose(controller._relative_velocity(sample), [.1, 0, 0, 0, 0, 0])
        edge.transform.translation.x = .1
        controller.tf_buffer.update(message(transforms=[edge]))
        np.testing.assert_allclose(controller._relative_velocity(sample), np.zeros(6))

    def test_relative_publishes_latched_sphere_tf_without_finger_decoder(self):
        controller, ros, hand = controller_for(mode='relative')
        hand.base_link = 'palm_lower'
        pose = np.eye(4)
        pose[:3, 3] = [.02, .03, .04]
        hand.sphere_frame.return_value = pose
        publisher = Mock()
        ros.Publisher.side_effect = None
        ros.Publisher.return_value = publisher
        transform = message(header=message(), child_frame_id='', transform=message(
            translation=message(), rotation=message()))
        with patch.dict(controller._publish_sphere_frame.__func__.__globals__,
                        {'TransformStamped': lambda: transform}):
            controller._publish_sphere_frame()
        ros.Publisher.assert_called_with('/tf_static',
            controller._publish_sphere_frame.__func__.__globals__['TFMessage'], queue_size=1, latch=True)
        result = publisher.publish.call_args.args[0].transforms[0]
        self.assertEqual(result.header.frame_id, 'palm_lower')
        self.assertEqual(result.child_frame_id, 'uhas_sphere')
        self.assertEqual([result.transform.translation.x, result.transform.translation.y,
                          result.transform.translation.z], [.02, .03, .04])
        hand.get_cmd.assert_not_called()
        hand.set_vectors.assert_not_called()

    def test_relative_rejects_synthetic_and_holding(self):
        controller, _, _ = controller_for(mode='relative')
        for packet in [dict(state='holding'), dict(state='engaged', synthetic=True), None]:
            controller._relative_callback(message(data=json.dumps(packet)))
            self.assertIsNone(controller._pending)


class SphereVelocityTests(unittest.TestCase):
    def test_uhas_defaults_match_running_fetch_controller(self):
        controller, _, _ = controller_for(mode='uhas')
        self.assertEqual(controller.arm_base_frame, 'torso_lift_link')
        self.assertEqual(controller.arm_palm_frame, 'wrist_roll_link')
        self.assertEqual(controller.command_frame, 'torso_lift_link')

    def test_sphere_axes_and_origin_shift_are_converted_to_base(self):
        controller, ros, _ = controller_for(mode='uhas')
        ros.Time.now.return_value.to_sec.return_value = 10.
        q = (0, 0, np.sin(np.pi/4), np.cos(np.pi/4))
        controller.tf_buffer.update(message(transforms=[
            tf_edge('torso_lift_link', 'uhas_sphere', (1, 0, 0), quaternion=q),
            tf_edge('torso_lift_link', 'wrist_roll_link', (2, 0, 0))]))
        # Sphere +X is base +Y. Rotation about sphere +Z requires another
        # +Y velocity at the endpoint, one metre further along base X.
        np.testing.assert_allclose(controller._wrist_velocity_in_root([1, 0, 0, 0, 0, 1]),
                                   [0, 2, 0, 0, 0, 1], atol=1e-12)
        np.testing.assert_allclose(controller._wrist_velocity_in_root([1, 0, 0, 0, 0, 0]),
                                   [0, 1, 0, 0, 0, 0], atol=1e-12)

    def test_uhas_rotation_compensation_uses_limited_angular_velocity(self):
        controller, ros, _ = controller_for(mode='uhas')
        ros.Time.now.return_value.to_sec.return_value = 10.
        controller.tf_buffer.update(message(transforms=[
            tf_edge('torso_lift_link', 'uhas_sphere'),
            tf_edge('torso_lift_link', 'wrist_roll_link', (1, 0, 0))]))
        np.testing.assert_allclose(controller._wrist_velocity_in_root([0, 0, 0, 0, 0, 3]),
                                   [0, 1.5, 0, 0, 0, 1.5], atol=1e-12)

    def test_base_commands_do_not_use_mobile_base_as_rotation_center(self):
        controller, ros, _ = controller_for(mode='uhas')
        ros.Time.now.return_value.to_sec.return_value = 10.
        controller.twist_frame = 'torso_lift_link'
        controller.tf_buffer.update(message(transforms=[
            tf_edge('torso_lift_link', 'wrist_roll_link', (2, 0, 0))]))
        np.testing.assert_allclose(controller._wrist_velocity_in_root([0, 0, 0, 0, 0, 1]),
                                   [0, 0, 0, 0, 0, 1], atol=1e-12)

    def test_missing_sphere_tf_stops_motion_but_keeps_fingers(self):
        controller, ros, _ = controller_for(mode='uhas')
        ros.Time.now.return_value.to_sec.return_value = 10.
        controller._startup_active = False
        controller._stale = False
        controller._input_callback(message(data=[.1] + [0]*20))
        controller.twist_pub.publish.side_effect = lambda _: controller._stop.set()
        controller._process_loop()
        twist = controller.twist_pub.publish.call_args.args[0]
        self.assertEqual(twist.header.frame_id, 'torso_lift_link')
        self.assertEqual([twist.twist.linear.x, twist.twist.linear.y, twist.twist.linear.z,
                          twist.twist.angular.x, twist.twist.angular.y, twist.twist.angular.z], [0]*6)
        self.assertEqual(controller.leap_pub.publish.call_count, 1)


def tf_edge(parent, child, xyz=(0, 0, 0), stamp=10., quaternion=(0, 0, 0, 1)):
    return message(header=message(frame_id=parent, stamp=message(to_sec=lambda: stamp)),
                   child_frame_id=child, transform=message(
                       translation=message(x=xyz[0], y=xyz[1], z=xyz[2]),
                       rotation=message(x=quaternion[0], y=quaternion[1],
                                        z=quaternion[2], w=quaternion[3])))


class TransformTests(unittest.TestCase):
    def test_composes_static_dynamic_rotation_and_inverse(self):
        cache = TransformCache()
        q = (0, 0, np.sin(np.pi/4), np.cos(np.pi/4))
        cache.update(message(transforms=[tf_edge('/base_link', 'arm', (1, 0, 0), quaternion=q)]))
        cache.update(message(transforms=[tf_edge('arm', 'palm_lower', (1, 0, 0), stamp=0)]), static=True)
        pose = cache.lookup('base_link', '/palm_lower', 10.01, .25)
        np.testing.assert_allclose(pose[:3, 3], [1, 1, 0], atol=1e-12)
        inverse = cache.lookup('palm_lower', 'base_link', 10.01, .25)
        np.testing.assert_allclose(pose @ inverse, np.eye(4), atol=1e-12)
        with self.assertRaisesRegex(ValueError, 'stale'):
            cache.lookup('base_link', 'palm_lower', 10.3, .25)

    def test_wall_clock_expiry_even_with_frozen_ros_time(self):
        cache = TransformCache()
        with patch('relative_wrist_servo.monotonic', return_value=1.):
            cache.update(message(transforms=[tf_edge('base_link', 'palm_lower')]))
        with patch('relative_wrist_servo.monotonic', return_value=2.):
            with self.assertRaisesRegex(ValueError, 'stale'):
                cache.lookup('base_link', 'palm_lower', 10., .25)

    def test_invalid_quaternion_and_missing_chain(self):
        cache = TransformCache()
        cache.update(message(transforms=[tf_edge('base_link', 'palm_lower', quaternion=(0, 0, 0, 0))]))
        with self.assertRaisesRegex(ValueError, 'missing'):
            cache.lookup('base_link', 'palm_lower', 10., .25)
