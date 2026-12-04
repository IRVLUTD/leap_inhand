#!/usr/bin/env python3
"""Export, check, and play hand-only NPZ recordings through the UHAS controller.

Export/check run without ROS. Play requires the same UHAS environment as the
controller. Wrist velocities are always zero; recorded arm motion is omitted.
"""

import argparse
import json
import time
import threading
from pathlib import Path

import numpy as np


JOINT_NAMES = ["joint_%d" % i for i in range(16)]
FORMAT = "fetch_uhas_hand_only_v1"
TOLERANCE = 1e-5


def make_hand():
    """Load the explicit three-vector sphere-reference hand used by recordings."""
    from uhas import UHAS

    hand = UHAS("leap", "right")
    # Recordings use the legacy 26-value layout, regardless of library defaults.
    hand.set_vectors(np.deg2rad([0.0, 45.0, 90.0]))
    hand.set_joint_order(JOINT_NAMES)
    return hand


def encode(hand, joints):
    """Encode motor-order joint targets as a 26-value action with zero wrist speed."""
    encompassing, laterals = hand.get_uhas(joints)
    action = np.concatenate((np.zeros(6), np.asarray(encompassing).reshape(-1),
                             np.asarray(laterals).reshape(-1)))
    if action.shape != (26,) or not np.isfinite(action).all():
        raise ValueError("UHAS returned an invalid action")
    return action


def validate_arrays(times, actions, joints):
    """Reject malformed timing, nonfinite values, and any wrist motion."""
    n = len(times)
    if (times.shape != (n,) or n < 2 or times[0] != 0
            or not np.isfinite(times).all() or not np.all(np.diff(times) > 0)):
        raise ValueError("time_s must start at zero and strictly increase (at least two frames)")
    if actions.shape != (n, 26) or joints.shape != (n, 16):
        raise ValueError("expected controller_action (n,26) and hand_joint_command (n,16)")
    if not np.isfinite(actions).all() or not np.isfinite(joints).all():
        raise ValueError("recording contains nonfinite values")
    if np.any(actions[:, :6] != 0):
        raise ValueError("this player supports hand-only recordings; wrist velocities must be zero")


def check_decode(hand, actions, joints):
    """Verify every exported action reconstructs its reference joints locally."""
    decoded = np.asarray([np.asarray(hand.get_cmd(a[6:21].reshape(5, 3),
                                                laterals=a[21:26])).reshape(16)
                          for a in actions])
    if not np.isfinite(decoded).all():
        raise ValueError("UHAS decoded nonfinite joint targets")
    error = float(np.max(np.abs(decoded - joints)))
    if error > TOLERANCE:
        raise ValueError("UHAS/model mismatch: maximum joint error %.6g rad exceeds %.6g"
                         % (error, TOLERANCE))
    return error


def export_sequence(source, destination, hand):
    """Re-encode a test-pack joint stream, retaining original arrays in a new file."""
    if source.resolve() == destination.resolve():
        raise ValueError("export must use a separate output file")
    with np.load(str(source), allow_pickle=False) as z:
        arrays = {key: z[key] for key in z.files}
    names = arrays["joint_names"].tolist()
    if len(names) != len(set(names)):
        raise ValueError("joint_names contains duplicates")
    command = np.asarray(arrays["joint_command"], dtype=float)
    if command.ndim != 2 or command.shape[1] != len(names):
        raise ValueError("joint_command columns do not match joint_names")
    joints = command[:, [names.index(name) for name in JOINT_NAMES]]
    if not np.isfinite(joints).all():
        raise ValueError("joint_command contains nonfinite hand targets")
    actions = np.asarray([encode(hand, q) for q in joints])
    times = np.asarray(arrays["time_s"], dtype=float)
    validate_arrays(times, actions, joints)
    error = check_decode(hand, actions, joints)
    arrays.update(controller_action=actions, hand_joint_command=joints,
                  controller_meta_json=json.dumps({
                      "format": FORMAT, "source": source.name,
                      "wrist_motion": "omitted", "max_joint_error_rad": error,
                      "note": "Original simulation reports apply to original joint_command only."
                  }))
    # Exclusive creation prevents overwriting either source or a previous export.
    with destination.open("xb") as stream:
        np.savez_compressed(stream, **arrays)
    print("Exported %d frames to %s; maximum reconstruction error %.3g rad"
          % (len(times), destination, error))


def load_sequence(path, hand):
    """Validate the file and its decoding against the currently installed UHAS."""
    with np.load(str(path), allow_pickle=False) as z:
        meta = json.loads(str(z["controller_meta_json"].item()))
        if meta.get("format") != FORMAT:
            raise ValueError("unsupported controller recording format")
        times = np.asarray(z["time_s"], dtype=float)
        actions = np.asarray(z["controller_action"], dtype=float)
        joints = np.asarray(z["hand_joint_command"], dtype=float)
    validate_arrays(times, actions, joints)
    error = check_decode(hand, actions, joints)
    print("Checked %d frames (%.2f s); maximum reconstruction error %.3g rad"
          % (len(times), times[-1], error))
    return times, actions


def measured_positions(state):
    """Return finite feedback in motor order, rejecting missing/duplicate joints."""
    if len(state.name) != 16 or set(state.name) != set(JOINT_NAMES):
        raise ValueError("feedback must name all 16 LEAP joints exactly once")
    if len(state.position) != 16 or not np.isfinite(state.position).all():
        raise ValueError("invalid measured hand positions")
    by_name = dict(zip(state.name, state.position))
    return np.array([by_name[name] for name in JOINT_NAMES])


def startup_duration(measured, target, minimum, speed):
    """Choose a cosine-ramp duration that bounds every joint's peak speed."""
    return max(minimum, np.pi * float(np.max(np.abs(target - measured))) / (2 * speed))


def startup_error_report(measured, target, tolerance):
    """Describe the worst joint error and all joints outside the arrival tolerance."""
    errors = np.abs(measured - target)
    worst = int(np.argmax(errors))
    outside = ", ".join("%s=%.4f" % (JOINT_NAMES[i], errors[i])
                        for i in np.flatnonzero(errors > tolerance)) or "none"
    return ("worst %s: measured %.4f, target %.4f, error %.4f rad; "
            "tolerance %.4f rad; joints outside tolerance (rad): %s"
            % (JOINT_NAMES[worst], measured[worst], target[worst],
               errors[worst], tolerance, outside))


class JointFeedback:
    """Cache one persistent subscription and reject stale observations by wall time."""

    def __init__(self, rospy, topic, message_type):
        self._lock = threading.Lock()
        self._latest = None
        self._rospy = rospy
        self._subscriber = rospy.Subscriber(topic, message_type, self._update, queue_size=1)

    def _update(self, state):
        with self._lock:
            self._latest = (state, time.monotonic())

    def get(self, timeout, after=None):
        """Wait for a recent sample, optionally received after a specified time."""
        deadline = time.monotonic() + timeout
        while not self._rospy.is_shutdown():
            now = time.monotonic()
            with self._lock:
                latest = self._latest
            if latest is not None:
                state, received = latest
                if now - received <= 0.25 and (after is None or received >= after):
                    return state
            if now >= deadline:
                break
            time.sleep(0.01)
        raise TimeoutError("no fresh hand feedback")

    def close(self):
        self._subscriber.unregister()


def play_sequence(args, hand, times, actions):
    """Stream interpolated hand actions after connecting and reading measured joints."""
    import rospy
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float64MultiArray

    rospy.init_node("uhas_sequence_player")
    feedback = JointFeedback(rospy, args.state_topic, JointState)
    try:
        pub = rospy.Publisher(args.topic, Float64MultiArray, queue_size=1)
        startup_pub = rospy.Publisher(args.startup_topic, JointState, queue_size=1)
        deadline = time.monotonic() + 10.0
        while pub.get_num_connections() == 0 or startup_pub.get_num_connections() == 0:
            if rospy.is_shutdown():
                return
            if time.monotonic() > deadline:
                raise ValueError("controller must subscribe to both %s and %s; restart the updated controller"
                                 % (args.topic, args.startup_topic))
            time.sleep(0.02)
        state = feedback.get(timeout=5.0)
        measured = measured_positions(state)
        target = np.asarray(hand.get_cmd(actions[0, 6:21].reshape(5, 3),
                                         laterals=actions[0, 21:26])).reshape(16)
        transition = startup_duration(measured, target, args.transition, args.startup_speed)
        rospy.loginfo("Moving hand to first pose over %.2f s (peak <= %.2f rad/s)",
                      transition, args.startup_speed)
        start = time.monotonic()
        while not rospy.is_shutdown():
            now = time.monotonic()
            fraction = min((now - start) / transition, 1.0)
            blend = 0.5 - 0.5 * np.cos(np.pi * fraction)
            positions = measured + blend * (target - measured)
            startup_pub.publish(JointState(name=JOINT_NAMES, position=positions.tolist()))
            if fraction >= 1.0:
                break
            time.sleep(max(0.0, 1.0 / args.rate - (time.monotonic() - now)))
        # Keep the endpoint alive while waiting for fresh feedback, so a stalled
        # hand cannot silently start the recording and the watchdog stays active.
        ramp_finished = time.monotonic()
        deadline = ramp_finished + args.startup_timeout
        next_report = time.monotonic()
        last_report = "no fresh joint feedback received after the startup ramp"
        last_observation = "none"
        while not rospy.is_shutdown():
            startup_pub.publish(JointState(name=JOINT_NAMES, position=target.tolist()))
            try:
                state = feedback.get(timeout=0.1, after=ramp_finished)
                measured = measured_positions(state)
                last_report = startup_error_report(measured, target, args.startup_tolerance)
                last_observation = last_report
                if np.max(np.abs(measured - target)) <= args.startup_tolerance:
                    rospy.loginfo("First pose reached within tolerance: %s", last_report)
                    break
            except TimeoutError:
                last_report = "no fresh joint feedback; last observation: " + last_observation
            if time.monotonic() >= next_report:
                rospy.loginfo("Waiting for first pose: %s", last_report)
                next_report = time.monotonic() + 1.0
            if time.monotonic() >= deadline:
                raise ValueError("hand did not reach the first pose within tolerance; "
                                 "playback was not started. " + last_report)
            time.sleep(0.02)
        if rospy.is_shutdown():
            return
        rospy.loginfo("Playing hand only at %.2fx; wrist velocity is zero", args.speed)
        start = time.monotonic()
        duration = times[-1] / args.speed
        while not rospy.is_shutdown():
            now = time.monotonic()
            elapsed = now - start
            t = elapsed * args.speed
            k = min(int(np.searchsorted(times, t, side="right")) - 1, len(times) - 1)
            if k == len(times) - 1:
                action = actions[-1]
            else:
                blend = (t - times[k]) / (times[k + 1] - times[k])
                action = actions[k] + blend * (actions[k + 1] - actions[k])
            pub.publish(Float64MultiArray(data=action.tolist()))
            if elapsed >= duration + 1.0:
                break
            # Wall time matches the controller's watchdog even if ROS time pauses.
            time.sleep(max(0.0, 1.0 / args.rate - (time.monotonic() - now)))
        rospy.loginfo("Playback ended; controller watchdog will hold measured hand positions")
    finally:
        feedback.close()


def main(argv=None):
    """Dispatch offline export/check or explicit ROS playback."""
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="mode", required=True)
    export = sub.add_parser("export", help="convert a test-pack NPZ; no ROS required")
    export.add_argument("source", type=Path)
    export.add_argument("destination", type=Path)
    check = sub.add_parser("check", help="check against installed UHAS without ROS")
    check.add_argument("path", type=Path)
    play = sub.add_parser("play", help="publish commands to ROS")
    play.add_argument("path", type=Path)
    play.add_argument("--topic", default="/uhas/hand_joints")
    play.add_argument("--state-topic", default="/leap_hand/state")
    play.add_argument("--speed", type=float, default=0.25)
    play.add_argument("--transition", type=float, default=3.0)
    play.add_argument("--rate", type=float, default=50.0)
    play.add_argument("--startup-topic", default="/uhas/hand_startup_joints")
    play.add_argument("--startup-speed", type=float, default=0.3,
                      help="maximum joint speed during startup, rad/s (default 0.3)")
    play.add_argument("--startup-tolerance", type=float, default=0.1,
                      help="joint error allowed before playback, rad (default 0.1)")
    play.add_argument("--startup-timeout", type=float, default=10.0,
                      help="seconds to wait for the first pose after the ramp (default 10)")
    args = parser.parse_args(argv)
    if args.mode == "play":
        if (not np.isfinite([args.speed, args.transition, args.rate, args.startup_speed,
                             args.startup_tolerance, args.startup_timeout]).all()
                or not 0 < args.speed <= 1 or args.transition <= 0 or args.rate < 20
                or args.startup_speed <= 0 or args.startup_tolerance <= 0
                or args.startup_timeout <= 0):
            parser.error("speed must be in (0,1], transition positive, rate >= 20 Hz, "
                         "and startup speed/tolerance/timeout positive")
    hand = make_hand()
    if args.mode == "export":
        export_sequence(args.source, args.destination, hand)
    else:
        times, actions = load_sequence(args.path, hand)
        if args.mode == "play":
            play_sequence(args, hand, times, actions)


if __name__ == "__main__":
    main()
