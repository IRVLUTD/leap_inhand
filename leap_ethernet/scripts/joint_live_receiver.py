#!/usr/bin/env python3
"""Receive final LEAP joints through SSH and publish to Fetch's shared controller.

Dry-run by default. With --send, publish named JointState positions in URDF
radians on /leap_hand/target_joints. Run joint_fetch_leap.launch on Fetch.
Installed with leap_ethernet; it needs no TeleKit or UHAS installation.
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


def format_positions(positions):
    """Format a joint preview without rounding the command values.

    Args:
        positions: Canonical motor-order positions in radians.

    Returns:
        Named positions rounded to three decimals for the terminal.
    """
    return " ".join("%s=%+.3f" % (name, q) for name, q in zip(JOINT_NAMES, positions))


def poll_state(url, max_age, timeout):
    """Read and validate a nonce-matched joint packet with bounded freshness.

    Args:
        url: Relay base URL reachable through the SSH tunnel.
        max_age: Maximum tracking age including HTTP round-trip seconds.
        timeout: Maximum request time in seconds.

    Returns:
        A version-one packet with validated LEAP positions when engaged.

    Raises:
        ValueError: Packet layout, version, positions or freshness is invalid.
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
        age = packet.get("age_s")
        if type(age) not in (int, float) or not math.isfinite(age) or age < 0:
            raise ValueError("invalid tracking target age")
        if age + elapsed > max_age:
            raise ValueError("tracking target too old (age %.0f ms + request %.0f ms; limit %.0f ms)"
                             % (age * 1000., elapsed * 1000., max_age * 1000.))
        if not isinstance(packet.get("engagement"), str) or not packet["engagement"]:
            raise ValueError("missing engagement id")
        packet["positions"] = validated_positions(packet.get("positions"), packet["joint_names"])
    return packet


class EngagementGate:
    """Latch interruptions and require a new laptop engagement after startup."""

    def __init__(self):
        """Initialize a receiver that has not observed the relay yet.

        Returns:
            None.
        """
        self.active = None
        self.blocked = None
        self.first_packet = True
        self.status = "waiting for relay; press e after receiver startup"

    def hold(self, reason):
        """Block the current engagement until the laptop creates a new one.

        Args:
            reason: Operator-facing explanation for stopping publication.

        Returns:
            None.
        """
        if self.active is not None:
            self.blocked = self.active
        self.active = None
        self.status = reason + "; press e on laptop for a new engagement"

    def accept(self, packet):
        """Decide whether a validated packet may be published.

        Args:
            packet: Validated relay packet, including its engagement token.

        Returns:
            True only for an engagement that has not been blocked.
        """
        if self.first_packet:
            self.first_packet = False
            if packet["state"] == "engaged":
                self.blocked = packet["engagement"]
        if packet["state"] != "engaged":
            self.hold(packet.get("reason", "operator stopped"))
            return False
        token = packet["engagement"]
        if token == self.blocked:
            self.status = "previous/interrupted engagement blocked; press e on laptop"
            return False
        self.active = token
        self.status = "publishing LEAP joint positions; wrist velocity zero"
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
    parser.add_argument("--topic", default="/leap_hand/target_joints")
    parser.add_argument("--max-age", type=float, default=.8)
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
        pub = rospy.Publisher(args.topic, JointState, queue_size=1)
    gate = EngagementGate()
    print("%s. Receive named LEAP joint positions in radians; wrist velocity zero.\n"
          "Press e on the laptop after this receiver is running."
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
                    elapsed = time.monotonic() - started
                    if packet["age_s"] + elapsed > args.max_age:
                        raise ValueError("tracking target expired before publication (age %.0f ms + poll %.0f ms; limit %.0f ms)"
                                         % (packet["age_s"] * 1000., elapsed * 1000., args.max_age * 1000.))
                    if args.send:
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
                    print(mode + " | wrist=0 | " + format_positions(packet["positions"]), flush=True)
                printed, last_status = now, gate.status
            time.sleep(max(0., .05 - (time.monotonic() - started)))
    except KeyboardInterrupt:
        pass
    finally:
        gate.hold("receiver stopped")
        print("Receiver stopped; controller watchdog holds the hand.", flush=True)


if __name__ == "__main__":
    main()
