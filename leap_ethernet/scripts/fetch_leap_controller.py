#!/usr/bin/env python3
"""Translate streamed UHAS actions into LEAP joint targets and Fetch wrist motion.

Subscribe to a 21-value Float64MultiArray: linear XYZ velocities (m/s), angular
XYZ velocities (rad/s), 10 encompassing values, then five lateral values.
Control vectors default to [0, 90] degrees; ~vector_phis_deg=[0,45,90] selects
the legacy 26-value layout for older publishers. Hybrid target actions use
~reference=open (default); legacy publishers need ~reference=sphere. UHAS
converts the finger values into absolute joint targets. Wrist velocities use
~twist_frame (default uhas_sphere). Fresh TF converts them to endpoint
velocities at wrist_roll_link in torso_lift_link before vector-norm limits. The sphere
pose comes from UHAS and is published as a static TF relative to the LEAP palm.

With ~input_mode=joints, subscribe instead to named JointState targets on
/leap_hand/target_joints: absolute URDF radians, joint_0 through joint_15,
reordered by name. This mode needs no UHAS installation and commands zero wrist
velocity. It shares the live startup ramp and watchdog with UHAS input.

With ~input_mode=relative, accept atomic JSON packets on /leap_hand/relative_target
from joint_live_receiver.py --send --arm. Sphere-relative wrist poses are mapped
onto an engagement-anchored robot sphere pose; fresh TF feedback drives a bounded
Cartesian pose servo in ~arm_base_frame (torso_lift_link). UHAS supplies the LEAP sphere geometry.

An independent watchdog stops expired wrist commands and holds recent measured
finger positions. Run in the Python 3 environment containing UHAS and ROS.
Initial arm and torso positioning remain manual. New UHAS input after startup or an
input timeout approaches the tracked pose from fresh measured joints at
~startup_speed (default 0.3 rad/s), then resumes normal tracking.

Named JointState targets on ~startup_topic (default /uhas/hand_startup_joints)
allow the sequence player to ramp from measured joints before UHAS playback.
They use the same worker/watchdog and always command zero wrist velocity.
"""

import json
import math
from pathlib import Path
import sys
import threading
from time import monotonic

import numpy as np
import rospy
from geometry_msgs.msg import TransformStamped, TwistStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, Header
from tf2_msgs.msg import TFMessage


# Support direct execution from a source checkout as well as catkin installs.
_SRC_DIR = Path(__file__).resolve().parents[1] / "src"
if str(_SRC_DIR) not in sys.path:
    sys.path.insert(0, str(_SRC_DIR))

from relative_wrist_servo import RelativeWristServo, TransformCache, quaternion_from_matrix


JOINT_NAMES = ["joint_%d" % index for index in range(16)]


def finite_vector(values, size):
    """Return a finite numeric list of the requested size, or raise ValueError."""
    result = [float(value) for value in values]
    if len(result) != size or not all(math.isfinite(value) for value in result):
        raise ValueError("expected %d finite values" % size)
    return result


class FetchLeapController:
    """Process the latest hand target while an independent watchdog stops stale motion."""

    def __init__(self):
        """Initialize the hand on the configured vector basis and start listeners.

        Returns:
            None. Starts the worker and watchdog without commanding a pose.
        """
        rospy.init_node("fetch_leap_controller")
        self.input_mode = rospy.get_param("~input_mode", "uhas")
        if self.input_mode not in ("uhas", "joints", "relative"):
            raise ValueError("input_mode must be uhas, joints or relative")
        default_topic = "/leap_hand/target_joints" if self.input_mode == "joints" else "/uhas/hand_joints"
        self.input_topic = rospy.get_param("~input_topic", default_topic)
        if self.input_mode == "relative":
            self.input_topic = rospy.get_param("~input_topic", "/leap_hand/relative_target")
        self.twist_topic = rospy.get_param("~twist_topic", "/arm_controller/cartesian_twist/command")
        self.leap_cmd_topic = rospy.get_param("~leap_cmd_topic", "/leap_hand/cmd")
        self.leap_state_topic = rospy.get_param("~leap_state_topic", "/leap_hand/state")
        self.arm_base_frame = rospy.get_param(
            "~arm_base_frame", "torso_lift_link")
        self.arm_palm_frame = rospy.get_param(
            "~arm_palm_frame", "wrist_roll_link")
        self.sphere_frame = rospy.get_param("~sphere_frame", "uhas_sphere")
        self.twist_frame = rospy.get_param("~twist_frame", self.sphere_frame)
        self.input_timeout = self._positive_param("~input_timeout", 0.25)
        self.startup_speed = self._positive_param("~startup_speed", 0.3)
        self.startup_tolerance = self._positive_param("~startup_tolerance", 0.1)
        self.max_linear_speed = self._positive_param("~max_linear_speed", 0.4)
        self.max_angular_speed = self._positive_param("~max_angular_speed", 1.5)
        self.input_size = 6
        self.hand = None
        if self.input_mode == "relative":
            self.wrist_servo = RelativeWristServo()
            self.twist_frame = self.arm_base_frame
            self.arm_linear_gain = self._positive_param("~arm_linear_gain", 1.0)
            self.arm_angular_gain = self._positive_param("~arm_angular_gain", 1.0)
        if self.input_mode in ("uhas", "relative"):
            from uhas import UHAS

            self.hand = UHAS("leap", "right")
        if self.input_mode == "uhas":
            self.vector_phis_deg = rospy.get_param("~vector_phis_deg", [0.0, 90.0])
            if self.vector_phis_deg not in ([0.0, 90.0], [0.0, 45.0, 90.0]):
                raise ValueError("vector_phis_deg must be [0,90] or [0,45,90]")
            self.n_vectors = len(self.vector_phis_deg)
            self.input_size = 6 + 5 * self.n_vectors + 5
            self.hand.set_vectors(np.deg2rad(self.vector_phis_deg))
            self.hand.set_joint_order(JOINT_NAMES)
            self.reference = rospy.get_param("~reference", "open")
            if self.reference not in ("open", "sphere"):
                raise ValueError("reference must be open or sphere")
            if self.reference == "open":
                # Match TeleKit's hybrid target layer; preserve all fitted laterals.
                opened = dict(zip(self.hand.get_joint_order(), self.hand.q_open()))
                for lateral, setter in ((False, self.hand.set_encompassing_ref), (True, self.hand.set_lateral_ref)):
                    setter([opened[n] for n in self.hand.get_joint_order(lateral=lateral, encompassing=not lateral)])
        if self.input_mode in ("uhas", "relative"):
            self._publish_sphere_frame()
        self.command_frame = self.arm_base_frame if self.input_mode in ("uhas", "relative") else self.twist_frame
        if self.input_mode in ("uhas", "relative"):
            self.tf_buffer = TransformCache()
            self.tf_sub = rospy.Subscriber("/tf", TFMessage, self.tf_buffer.update, queue_size=100)
            self.tf_static_sub = rospy.Subscriber(
                "/tf_static", TFMessage, lambda msg: self.tf_buffer.update(msg, static=True), queue_size=100)
        if self.input_mode == "uhas":
            rospy.loginfo("UHAS wrist input=%s; command root=%s endpoint=%s",
                          self.twist_frame, self.command_frame, self.arm_palm_frame)
        self._lock = threading.RLock()
        self._stop = threading.Event()
        self._work = threading.Event()
        self._pending = None
        # Timestamp of the input behind the last published command, not solve completion.
        self._last_command_time = None
        self._stale = True
        self._hand_state = None
        self._startup_active = True
        self._startup_command = None
        self._startup_time = None
        self.twist_pub = rospy.Publisher(self.twist_topic, TwistStamped, queue_size=1)
        self.leap_pub = rospy.Publisher(self.leap_cmd_topic, JointState, queue_size=1)
        rospy.on_shutdown(self._shutdown)
        self.state_sub = rospy.Subscriber(
            rospy.get_param("~leap_state_topic", "/leap_hand/state"),
            JointState, self._state_callback, queue_size=1,
        )
        if self.input_mode == "relative":
            from std_msgs.msg import String
            self.input_sub = rospy.Subscriber(self.input_topic, String, self._relative_callback, queue_size=1)
        elif self.input_mode == "joints":
            self.input_sub = rospy.Subscriber(
                self.input_topic, JointState,
                lambda message: self._startup_callback(message, ramp=True), queue_size=1,
            )
        else:
            self.input_sub = rospy.Subscriber(self.input_topic, Float64MultiArray, self._input_callback, queue_size=1)
            self.startup_sub = rospy.Subscriber(
                rospy.get_param("~startup_topic", "/uhas/hand_startup_joints"),
                JointState, self._startup_callback, queue_size=1,
            )
        self._processor = threading.Thread(target=self._process_loop)
        self._processor.daemon = True
        self._processor.start()
        self._watchdog = threading.Thread(target=self._watchdog_loop)
        self._watchdog.daemon = True
        self._watchdog.start()
        rospy.loginfo("Fetch/LEAP ready in %s mode; waiting for input. Arm and torso positioning are manual.", self.input_mode)

    def _publish_sphere_frame(self):
        """Expose UHAS's fixed sphere pose in the robot's TF tree."""
        pose = np.asarray(self.hand.sphere_frame(), dtype=float)
        xyz = rospy.get_param("~sphere_xyz", [])
        rpy = rospy.get_param("~sphere_rpy", [])
        if len(xyz) or len(rpy):
            if not len(xyz) or not len(rpy):
                raise ValueError("sphere_xyz and sphere_rpy must both be set")
            from relative_wrist_servo import rotation as rotation_from_rpy
            pose = np.eye(4)
            pose[:3, 3] = finite_vector(xyz, 3)
            pose[:3, :3] = rotation_from_rpy(finite_vector(rpy, 3))
        rospy.loginfo("Sphere TF parent=%s child=%s pose=%s", self.hand.base_link,
                      self.sphere_frame, pose.tolist())
        transform = TransformStamped()
        transform.header.stamp = rospy.Time.now()
        # UHAS base_link names the hand's palm, not Fetch's mobile base_link.
        transform.header.frame_id = self.hand.base_link
        transform.child_frame_id = self.sphere_frame
        translation = transform.transform.translation
        translation.x, translation.y, translation.z = pose[:3, 3]
        rotation = transform.transform.rotation
        rotation.x, rotation.y, rotation.z, rotation.w = quaternion_from_matrix(pose)
        # Match StaticTransformBroadcaster without loading tf2's compiled extension.
        self._sphere_tf_pub = rospy.Publisher("/tf_static", TFMessage, queue_size=1, latch=True)
        self._sphere_tf_pub.publish(TFMessage(transforms=[transform]))

    @staticmethod
    def _positive_param(name, default):
        """Read a finite positive scalar ROS parameter."""
        value = finite_vector([rospy.get_param(name, default)], 1)[0]
        if value <= 0.0:
            raise rospy.ROSException("%s must be greater than zero" % name)
        return value

    def _state_callback(self, message):
        """Cache measured motor-order positions for holding the hand when input ends."""
        try:
            positions = finite_vector(message.position, 16)
            if len(message.name) != 16 or set(message.name) != set(JOINT_NAMES):
                return
            by_name = dict(zip(message.name, positions))
            positions = [by_name[name] for name in JOINT_NAMES]
        except (ValueError, TypeError, OverflowError):
            return
        with self._lock:
            self._hand_state = (positions, monotonic())

    @staticmethod
    def _clamp(vector, maximum):
        """Limit a velocity vector by its Euclidean norm, avoiding overflow."""
        vector = np.asarray(vector, dtype=float)
        scale = float(np.max(np.abs(vector)))
        if scale == 0.0:
            return vector
        unit = vector / scale
        norm = float(np.linalg.norm(unit))
        return vector if scale <= maximum / norm else unit * (maximum / norm)

    def _publish_zero_twist(self):
        """Publish a wrist stop without changing the arm configuration."""
        twist = TwistStamped()
        twist.header.stamp = rospy.Time.now()
        twist.header.frame_id = getattr(self, "command_frame", self.twist_frame)
        self.twist_pub.publish(twist)

    def _hold_hand(self):
        """Hold recent measured positions, or leave the last target if feedback is stale."""
        if self._hand_state is not None:
            positions, received = self._hand_state
            if monotonic() - received <= self.input_timeout:
                self.leap_pub.publish(JointState(
                    header=Header(stamp=rospy.Time.now()), name=JOINT_NAMES, position=positions,
                ))

    def _ramp_hand(self, target, now):
        """Approach a live target slowly until the measured hand has caught up.

        Args:
            target: Decoded target positions in motor joint order.
            now: Current monotonic time in seconds.

        Returns:
            Bounded joint targets, or None while waiting for fresh feedback.
            The first command after a hold is the measured pose. Once aligned,
            subsequent commands pass through for normal live tracking.
        """
        if self._stale:
            self._startup_active = True
            self._startup_command = None
        if not self._startup_active:
            return target
        if self._hand_state is None or now - self._hand_state[1] > self.input_timeout:
            self._startup_command = None
            self._publish_zero_twist()
            rospy.logwarn_throttle(2.0, "Waiting for fresh LEAP feedback before startup motion")
            return None
        measured = np.asarray(self._hand_state[0], dtype=float)
        target = np.asarray(target, dtype=float)
        if self._startup_command is None:
            self._startup_command = measured.copy()
            rospy.loginfo("Approaching the live hand pose at at most %.3f rad/s", self.startup_speed)
        else:
            # A delayed callback must not spend a long pause as one large step.
            dt = min(max(now - self._startup_time, 0.0), self.input_timeout)
            step = self.startup_speed * dt
            self._startup_command += np.clip(target - self._startup_command, -step, step)
        self._startup_time = now
        if (np.max(np.abs(target - self._startup_command)) <= 1e-6
                and np.max(np.abs(target - measured)) <= self.startup_tolerance):
            self._startup_active = False
            rospy.loginfo("Initial hand pose reached; following live tracking")
        return self._startup_command.tolist()

    def _watchdog_loop(self):
        """Stop expired commands even while a solve blocks or ROS time pauses."""
        while not self._stop.wait(min(0.05, self.input_timeout / 2.0)):
            with self._lock:
                if (self._last_command_time is not None
                        and monotonic() - self._last_command_time > self.input_timeout):
                    self._publish_zero_twist()
                    if not self._stale:
                        self._hold_hand()
                        self._stale = True

    def _input_callback(self, message):
        """Replace the pending action after checking its configured layout.

        Args:
            message: Float64MultiArray with wrist velocities and hand values.

        Returns:
            None. Invalid packets leave the pending action unchanged.
        """
        received = monotonic()
        try:
            values = finite_vector(message.data, self.input_size)
        except (ValueError, TypeError, OverflowError):
            rospy.logwarn_throttle(2.0, "UHAS input must contain exactly %d finite values" % self.input_size)
            return
        with self._lock:
            if not self._stop.is_set():
                self._pending = (values, received, None, True)
                self._work.set()

    def _wrist_velocity_in_root(self, values):
        """Convert sphere-origin velocity to controlled-link velocity in root axes.

        Includes the lever arm for rotation about the sphere center. This is a
        point-velocity shift, not the adjoint using the mobile-base origin.
        """
        values = np.asarray(values[:6], dtype=float)
        if not np.any(values):
            return values.tolist()
        now = rospy.Time.now().to_sec()
        source = self.tf_buffer.lookup(self.arm_base_frame, self.twist_frame, now, self.input_timeout)
        controlled = self.tf_buffer.lookup(self.arm_base_frame, self.arm_palm_frame, now, self.input_timeout)
        linear = source[:3, :3] @ values[:3]
        angular = self._clamp(source[:3, :3] @ values[3:6], self.max_angular_speed)
        if self.twist_frame == self.sphere_frame:
            linear += np.cross(angular, controlled[:3, 3] - source[:3, 3])
        rospy.loginfo_throttle(1.0, "Wrist conversion: %s origin -> %s origin, expressed in %s" % (
            self.twist_frame, self.arm_palm_frame, self.arm_base_frame))
        return finite_vector(list(linear) + list(angular), 6)

    def _relative_callback(self, message):
        """Queue one atomic finger/wrist sample, validated independently of receiver."""
        from joint_live_receiver import format_wrist, validated_positions, validated_wrist
        try:
            packet = json.loads(message.data)
            if (packet.get("state") != "engaged" or packet.get("synthetic") is not False
                    or not isinstance(packet.get("engagement"), str) or not packet["engagement"]):
                raise ValueError("relative target must be engaged and nonsynthetic")
            target = validated_positions(packet.get("positions"), packet.get("joint_names"))
            wrist = validated_wrist(packet.get("wrist"))
        except (ValueError, TypeError, AttributeError):
            rospy.logwarn_throttle(2.0, "Invalid relative hand target")
            return
        rospy.loginfo_throttle(1.0, "Relative wrist target | " + format_wrist(wrist))
        with self._lock:
            if not self._stop.is_set():
                self._pending = ((packet["engagement"], wrist), monotonic(), target, True)
                self._work.set()

    def _relative_velocity(self, sample):
        """Servo sphere-center displacement in controller-root axes using fresh TF."""
        token, wrist = sample
        if wrist is None:
            return [0.0] * 6
        now = rospy.Time.now().to_sec()
        measured = self.tf_buffer.lookup(
            self.arm_base_frame, self.sphere_frame, now, self.input_timeout)
        endpoint = self.tf_buffer.lookup(
            self.arm_base_frame, self.arm_palm_frame, now, self.input_timeout)
        new_anchor = self.wrist_servo.token != token
        velocity = self.wrist_servo.velocity(token, wrist, measured,
                                             self.arm_linear_gain, self.arm_angular_gain)
        if new_anchor:
            axes = self.wrist_servo.anchor[:3, :3]
            rospy.loginfo(
                "Wrist anchor: %s -> %s; sphere +X/+Y/+Z directions in %s: %s / %s / %s",
                self.arm_base_frame, self.sphere_frame, self.arm_base_frame,
                axes[:, 0].tolist(), axes[:, 1].tolist(), axes[:, 2].tolist())
        desired_position = measured[:3, 3] + np.asarray(velocity[:3]) / self.arm_linear_gain
        rospy.loginfo_throttle(1.0, "Sphere feedback in %s: measured_xyz_m=%s target_xyz_m=%s" % (
            self.arm_base_frame, np.round(measured[:3, 3], 4).tolist(),
            np.round(desired_position, 4).tolist()))
        # The servo computes velocity at the sphere center. Fetch controls the
        # wrist origin, so shift the linear velocity using the angular command
        # that will actually be sent after its speed limit.
        angular = self._clamp(velocity[3:6], self.max_angular_speed)
        linear = np.asarray(velocity[:3]) + np.cross(
            angular, endpoint[:3, 3] - measured[:3, 3])
        return finite_vector(list(linear) + list(angular), 6)

    def _startup_callback(self, message, ramp=False):
        """Accept named joint targets with zero wrist motion.

        Args:
            message: JointState containing all sixteen LEAP joint names and targets.
            ramp: Apply the shared live startup ramp; False for sequence playback.

        Returns:
            None. Queues validated targets for the worker and watchdog.
        """
        received = monotonic()
        try:
            positions = finite_vector(message.position, 16)
            if len(message.name) != 16 or set(message.name) != set(JOINT_NAMES):
                raise ValueError("expected all 16 joint names")
            by_name = dict(zip(message.name, positions))
            target = [by_name[name] for name in JOINT_NAMES]
        except (ValueError, TypeError, OverflowError):
            rospy.logwarn_throttle(2.0, "Invalid named hand joint target")
            return
        with self._lock:
            if not self._stop.is_set():
                self._pending = ([0.0] * self.input_size, received, target, ramp)
                self._work.set()

    def _process_loop(self):
        """Decode the newest action and discard results that arrive too late.

        Returns:
            None after shutdown. Publishes joint targets and bounded wrist velocity.
        """
        while not self._stop.is_set():
            self._work.wait(0.1)
            with self._lock:
                frame = self._pending
                self._pending = None
                self._work.clear()
            if frame is None:
                continue
            values, received, startup_target, ramp = frame
            if monotonic() - received > self.input_timeout:
                continue
            # Solve outside the lock so the watchdog can stop motion during a slow solve.
            try:
                if startup_target is not None:
                    target = startup_target
                else:
                    end = 6 + 5 * self.n_vectors
                    bending = np.asarray(values[6:end], dtype=float).reshape(5, self.n_vectors)
                    target = finite_vector(self.hand.get_cmd(bending, laterals=np.asarray(values[end:])), 16)
            except Exception as error:
                with self._lock:
                    if not self._stop.is_set():
                        self._publish_zero_twist()
                        self._hold_hand()
                        self._stale = True
                rospy.logerr_throttle(2.0, "Could not process UHAS frame: %s" % error)
                continue
            with self._lock:
                if self._stop.is_set() or monotonic() - received > self.input_timeout:
                    continue
                if ramp:
                    # Also detect a gap if the worker runs before the watchdog.
                    if self._last_command_time is not None and monotonic() - self._last_command_time > self.input_timeout:
                        self._stale = True
                    target = self._ramp_hand(target, monotonic())
                    if target is None:
                        continue
                else:
                    # Sequence playback already supplies its own measured-pose ramp.
                    self._startup_active = False
                    self._startup_command = None
                if self.input_mode == "relative":
                    try:
                        # Capture the anchor even during the finger startup ramp.
                        values = finite_vector(self._relative_velocity(values), 6)
                        if self._startup_active:
                            values = [0.0] * 6
                    except Exception as error:
                        values = [0.0] * 6
                        rospy.logwarn_throttle(2.0, "Arm paused: %s" % error)
                if self.input_mode == "uhas":
                    try:
                        values = self._wrist_velocity_in_root(values)
                    except Exception as error:
                        values = [0.0] * 6
                        rospy.logwarn_throttle(2.0, "Arm paused: %s" % error)
                now = rospy.Time.now()
                self.leap_pub.publish(JointState(header=Header(stamp=now), name=JOINT_NAMES, position=target))
                twist = TwistStamped()
                twist.header.stamp = now
                twist.header.frame_id = getattr(self, "command_frame", self.twist_frame)
                twist.twist.linear.x, twist.twist.linear.y, twist.twist.linear.z = self._clamp(values[:3], self.max_linear_speed)
                twist.twist.angular.x, twist.twist.angular.y, twist.twist.angular.z = self._clamp(values[3:6], self.max_angular_speed)
                if self.input_mode == "relative":
                    linear, angular = twist.twist.linear, twist.twist.angular
                    rospy.loginfo_throttle(1.0, "Arm command in %s: linear_m_s=%s angular_rad_s=%s startup=%s" % (
                        self.twist_frame,
                        [round(v, 4) for v in (linear.x, linear.y, linear.z)],
                        [round(v, 4) for v in (angular.x, angular.y, angular.z)], self._startup_active))
                self.twist_pub.publish(twist)
                self._last_command_time = received
                self._stale = False

    def _shutdown(self):
        """Stop streaming and hold position without initiating any recovery motion."""
        with self._lock:
            if self._stop.is_set():
                return
            self._stop.set()
            self._pending = None
            self._work.set()
            self._publish_zero_twist()
            self._hold_hand()


def main():
    """Listen until manually stopped; startup and shutdown never tuck the arm."""
    FetchLeapController()
    rospy.spin()


if __name__ == "__main__":
    main()
