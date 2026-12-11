#!/usr/bin/env python3
"""Receive final LEAP joints through SSH and publish to Fetch's shared controller.

Dry-run by default. With --send --arm, publish fingers and sphere-relative wrist
poses on /leap_hand/relative_target. Run joint_fetch_leap.launch on Fetch.
With --send alone, publish JointState positions on /leap_hand/target_joints;
launch with input_mode:=joints for that finger-only path.
Installed with leap_ethernet; it needs no TeleKit or UHAS installation.
Optional sphere-relative wrist XYZ (metres) and RPY (radians) are received and
shown in the preview; use --arm with the relative controller to move Fetch.
"""

import argparse
import json
import math
import time
import uuid
from urllib.request import urlopen

# Keep this wire contract aligned with the laptop relay. The receiver is deployed alone.
VERSION = 1
LAYOUT = "named_joint_positions"
TARGET = "leap_right"
UNITS = "rad"
JOINT_NAMES = ["joint_%d" % index for index in range(16)]


def validated_positions(values, joint_names):
    """Validate and reorder absolute URDF joint positions into motor order.

    Args:
        values: Sixteen finite numeric positions in radians.
        joint_names: Names corresponding to values, all joint_0 through joint_15.

    Returns:
        A new list of positions in numeric motor order.

    Raises:
        ValueError: Names or positions are missing, duplicated or invalid.
    """
    if (not isinstance(joint_names, list) or len(joint_names) != 16
            or not all(isinstance(name, str) for name in joint_names)
            or set(joint_names) != set(JOINT_NAMES)
            or not isinstance(values, list) or len(values) != 16
            or not all(type(v) in (int, float) and math.isfinite(v) for v in values)):
        raise ValueError("expected all 16 LEAP joint names and finite positions in radians")
    by_name = dict(zip(joint_names, values))
    return [float(by_name[name]) for name in JOINT_NAMES]


def validated_wrist(wrist):
    """Return an optional sphere-relative pose; invalid poses do not block fingers."""
    if not isinstance(wrist, dict) or wrist.get("frame") != "sphere_relative":
        return None
    for field in ("xyz", "rpy"):
        values = wrist.get(field)
        if (not isinstance(values, list) or len(values) != 3
                or not all(type(v) in (int, float) and math.isfinite(v) for v in values)):
            return None
    return {"frame": "sphere_relative",
            "xyz": [float(v) for v in wrist["xyz"]],
            "rpy": [float(v) for v in wrist["rpy"]]}


def format_wrist(wrist):
    """Preview sphere-relative XYZ in metres and fixed-axis XYZ RPY in radians."""
    if wrist is None:
        return "wrist=unavailable"
    return "wrist(sphere_relative) xyz_m=(%s) rpy_rad=(%s)" % (
        ", ".join("%+.3f" % v for v in wrist["xyz"]),
        ", ".join("%+.3f" % v for v in wrist["rpy"]))


def format_positions(positions):
    """Format a joint preview without rounding the command values.

    Args:
        positions: Canonical motor-order positions in radians.

    Returns:
        Named positions rounded to three decimals for the terminal.
    """
    return " ".join("%s=%+.3f" % (name, q) for name, q in zip(JOINT_NAMES, positions))


def poll_state(url, max_age, timeout):
    """Read and validate a nonce-matched joint packet regardless of target age.

    Args:
        url: Relay base URL reachable through the SSH tunnel.
        max_age: Legacy option retained for caller compatibility.
        timeout: Maximum request time in seconds.

    Returns:
        A version-one packet with validated LEAP positions when engaged and an
        optional validated wrist pose (None if absent or invalid).

    Raises:
        ValueError: Packet layout, version, positions or request nonce is invalid.
    """
    nonce, started = uuid.uuid4().hex, time.monotonic()
    with urlopen(url.rstrip("/") + "/state?nonce=" + nonce, timeout=timeout) as response:
        raw = response.read(16385)
    elapsed = time.monotonic() - started
    if len(raw) > 16384:
        raise ValueError("relay response too large")
    packet = json.loads(raw)
    if (not isinstance(packet, dict) or packet.get("v") != VERSION
            or packet.get("layout") != LAYOUT
            or packet.get("target") != TARGET or packet.get("units") != UNITS
            or packet.get("joint_names") != JOINT_NAMES
            or packet.get("nonce") != nonce or elapsed > timeout
            or type(packet.get("synthetic")) is not bool
            or packet.get("state") not in ("holding", "engaged")):
        raise ValueError("invalid, incompatible or delayed LEAP joint relay response")
    if packet["state"] == "engaged":
        if not isinstance(packet.get("engagement"), str) or not packet["engagement"]:
            raise ValueError("missing engagement id")
        packet["positions"] = validated_positions(packet.get("positions"), packet["joint_names"])
    packet["wrist"] = validated_wrist(packet.get("wrist"))
    return packet


class EngagementGate:
    """Follow valid engaged packets and honor the laptop terminal Stop state."""

    def __init__(self):
        """Initialize a receiver that has not observed the relay yet.

        Returns:
            None.
        """
        self.active = None
        self.status = "waiting for relay"

    def hold(self, reason):
        """Pause publication until another usable engaged packet arrives.

        Args:
            reason: Operator-facing explanation for stopping publication.

        Returns:
            None.
        """
        self.active = None
        self.status = reason

    def accept(self, packet):
        """Decide whether a validated packet may be published.

        Args:
            packet: Validated relay packet, including its engagement token.

        Returns:
            True for every valid engaged packet, including after interruptions.
        """
        if packet["state"] != "engaged":
            self.hold(packet.get("reason", "operator stopped"))
            return False
        token = packet["engagement"]
        self.active = token
        self.status = "following LEAP joints and optional relative wrist"
        return True


def main(argv=None):
    """Poll the relay and optionally publish joint targets to the shared controller.

    Args:
        argv: Command-line arguments, or None for the process arguments.

    Returns:
        None after interruption or ROS shutdown.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--relay", default="http://127.0.0.1:8790")
    parser.add_argument("--send", action="store_true")
    parser.add_argument("--arm", action="store_true", help="send fingers and relative wrist to the relative controller")
    parser.add_argument("--topic", default="/leap_hand/target_joints")
    parser.add_argument("--max-age", type=float, default=.8,
                        help="legacy option; target age is ignored")
    parser.add_argument("--request-timeout", type=float, default=.15)
    args = parser.parse_args(argv)
    if (not all(math.isfinite(v) and v > 0 for v in (args.max_age, args.request_timeout))
            or args.request_timeout > .15):
        parser.error("ages must be positive and finite; request-timeout must be <= 0.15 s")
    rospy, pub = None, None
    if args.send:
        import rospy
        from sensor_msgs.msg import JointState

        rospy.init_node("joint_live_receiver")
        if args.arm:
            from std_msgs.msg import String
            if args.topic == "/leap_hand/target_joints":
                args.topic = "/leap_hand/relative_target"
            pub = rospy.Publisher(args.topic, String, queue_size=1)
        else:
            pub = rospy.Publisher(args.topic, JointState, queue_size=1)
    gate = EngagementGate()
    print("%s. Receive LEAP joints and sphere-relative wrist poses.\n"
          "Following valid targets automatically; s on the laptop stops, e resumes."
          % ("SENDING joints to " + args.topic if args.send else "DRY RUN: no ROS commands"), flush=True)
    printed, last_status = 0., ""
    try:
        while rospy is None or not rospy.is_shutdown():
            started = time.monotonic()
            positions = None
            try:
                packet = poll_state(args.relay, args.max_age, args.request_timeout)
                if gate.accept(packet):
                    if args.send:
                        if packet["synthetic"]:
                            raise ValueError("synthetic source cannot command the robot")
                        if pub.get_num_connections() == 0:
                            raise ValueError("no controller subscribed to " + args.topic)
                    positions = packet["positions"]
                    if args.send:
                        if args.arm:
                            pub.publish(String(data=json.dumps(packet)))
                        else:
                            pub.publish(JointState(name=JOINT_NAMES, position=positions))
            except (OSError, ValueError, KeyError, TypeError) as error:
                positions = None
                gate.hold(str(error))
            now = time.monotonic()
            if now - printed > 1. or gate.status != last_status:
                if positions is None:
                    print("HOLD | " + gate.status, flush=True)
                else:
                    mode = "SEND" if args.send else "DRY RUN"
                    print(mode + " | " + format_wrist(packet.get("wrist"))
                          + " | " + format_positions(packet["positions"]), flush=True)
                printed, last_status = now, gate.status
            time.sleep(max(0., .05 - (time.monotonic() - started)))
    except KeyboardInterrupt:
        pass
    finally:
        gate.hold("receiver stopped")
        print("Receiver stopped; controller watchdog holds the hand.", flush=True)


if __name__ == "__main__":
    main()
