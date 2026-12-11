# Commanding the hand and arm

Start one of the four listeners below, then publish from your own command
source. Each launch includes the Ethernet driver; run one at a time and stop
other hand/arm publishers before switching.

[Prepare the Fetch terminal](README.md#set-up-each-fetch-terminal), power the
hand, and ensure the OpenRB-150 is reachable. Arm control requires Fetch's
existing controllers and robot TF. Position the arm and torso manually.
The driver enables torque and holds the initial measured finger pose on startup.

Message layouts below are schematic: replace angle/value placeholders with
finite numbers and expand abbreviated arrays to sixteen entries. Finger
angles are absolute radians; do not add a pi offset.

## 1. Finger joint targets

```bash
roslaunch leap_ethernet joint_fetch_leap.launch input_mode:=joints
```

**Input:** `/leap_hand/target_joints` — `sensor_msgs/JointState`

```yaml
name: [joint_0, joint_1, joint_2, joint_3, joint_4, joint_5, joint_6, joint_7,
       joint_8, joint_9, joint_10, joint_11, joint_12, joint_13, joint_14, joint_15]
position: [q0, q1, q2, q3, q4, q5, q6, q7, q8, q9, q10, q11, q12, q13, q14, q15]
```

Include every joint exactly once. Positions are matched by name;
`velocity` and `effort` are unused. This mode needs no UHAS and publishes
**zero arm velocity**. Use method 4 for independent arm control.

## 2. Fingers and relative wrist pose

```bash
roslaunch leap_ethernet joint_fetch_leap.launch
```

**Input:** `/leap_hand/relative_target` — `std_msgs/String`, with this JSON
inside `data`:

```text
{
  "state": "engaged",
  "synthetic": false,
  "engagement": "anchor-1",
  "joint_names": ["joint_0", ..., "joint_15"],
  "positions": [q0, ..., q15],
  "wrist": {
    "frame": "sphere_relative",
    "xyz": [0.0, 0.0, 0.0],
    "rpy": [0.0, 0.0, 0.0]
  }
}
```

Requires UHAS. Include all sixteen named finger angles. Wrist XYZ is in
metres; RPY is fixed-axis XYZ roll/pitch/yaw in radians. Both describe offsets
from the robot sphere pose captured on the first valid wrist sample for an
engagement. Keep the nonempty `engagement` string fixed until re-anchoring;
start a new engagement with zero offsets. Repeated poses hold the same target.
These are the `uhas_sphere` axes fixed at engagement. The controller converts
the pose error into wrist endpoint velocity in `torso_lift_link` for Fetch.

Only engaged, nonsynthetic input is accepted; use methods 1 or 3 for synthetic
routines. Missing or invalid wrist data stops the arm while fingers can
continue. See [Frames and RViz](frames_and_rviz.md) for the pose mapping.

## 3. UHAS actions and wrist velocities

```bash
roslaunch leap_ethernet uhas_fetch_leap.launch
```

**Input:** `/uhas/hand_joints` — `std_msgs/Float64MultiArray`

```yaml
layout: {dim: [], data_offset: 0}
data: [vx, vy, vz, wx, wy, wz,
       e0, e1, e2, e3, e4, e5, e6, e7, e8, e9,
       l0, l1, l2, l3, l4]
```

Requires UHAS. The default 21-value layout is:

| Values | Meaning |
| --- | --- |
| `vx, vy, vz` | Sphere-center linear velocity, m/s |
| `wx, wy, wz` | Angular velocity, rad/s |
| `e0` … `e9` | Two encompassing values per finger plane |
| `l0` … `l4` | One lateral value per finger plane |

Finger planes are pinky, ring, middle, index, thumb; LEAP's ring represents
both pinky and ring planes. Hand values are UHAS actions, not joint angles.
Match your encoder to the default `vector_phis_deg:='[0,90]'` and
`reference:=open`. Zero hand values request the reference action, not a hold
of the current fingers.

For three vectors, add `vector_phis_deg:='[0,45,90]'`: the array then contains
six wrist values, fifteen encompassing values, and five lateral values
(26 total). Add `reference:=sphere` if your encoder uses that reference.

Wrist velocities use the moving `uhas_sphere` axes by default. See
[Frames and RViz](frames_and_rviz.md#uhas-actions-velocities-in-the-moving-sphere-axes)
for frame conversion and rotation-center handling.

## 4. Direct driver and independent arm control

```bash
roslaunch leap_ethernet leap_ethernet.launch
```

**Hand input:** `/leap_hand/cmd` — `sensor_msgs/JointState`

```yaml
position: [q0, q1, q2, q3, q4, q5, q6, q7, q8, q9, q10, q11, q12, q13, q14, q15]
```

Supply exactly sixteen positions in **numeric motor order**, `joint_0`
through `joint_15`. The driver ignores `name`, `velocity`, and `effort`.
There is **no startup ramp or command timeout**: it keeps writing the last
finger target at 30 Hz by default. Your code handles interpolation, limits,
and stopping.

The driver does not command the arm. For independent arm control, publish to
Fetch's existing `/arm_controller/cartesian_twist/command` —
`geometry_msgs/TwistStamped`:

```yaml
header:
  stamp: <current ROS time>
  frame_id: torso_lift_link
twist:
  linear: {x: vx, y: vy, z: vz}
  angular: {x: wx, y: wy, z: wz}
```

This direct Fetch input uses **wrist endpoint** velocities in `torso_lift_link`:
m/s for linear, rad/s for angular. Methods 2 and 3 accept sphere-based commands
and perform the conversion for you. Confirm the active Fetch Cartesian
configuration matches; `torso_lift_link` is the configured controller root,
not a universal arm-control frame.
Arm stopping and limits belong to your application and the Fetch controller;
this launch supplies no arm watchdog or TF conversion.

## Controller behavior and feedback

Methods 1–3 run the shared controller. Stream commands continuously, for
example at 30 Hz. Its default `input_timeout` is 0.25 s, based on receipt time.
On timeout it stops the wrist and holds recent measured fingers; with stale
feedback, the last finger target remains. Torque stays enabled.

The finger startup ramp requires fresh feedback and runs at `startup_speed`
(default 0.3 rad/s per joint), including after a timeout. Method 2 holds the
arm still during the ramp; method 3 can apply wrist velocities during it.
Missing/stale TF pauses arm commands while fingers can continue. Default arm
velocity norm limits are 0.4 m/s and 1.5 rad/s.

Methods 1–3 publish to `/leap_hand/cmd` and
`/arm_controller/cartesian_twist/command`; send your commands to their input
interfaces above to avoid competing with those outputs.

| Feedback topic | Type | Contents |
| --- | --- | --- |
| `/leap_hand/state` | `sensor_msgs/JointState` | Position (rad), velocity (rad/s), `effort` as current (mA) |
| `/leap_hand/is_halted` | `std_msgs/Bool` | Motor fault status; commands are ignored while halted |
| `/joint_states` | `sensor_msgs/JointState` | Hand feedback relayed by methods 1–3 |

While halted, state messages contain cached measurements with new timestamps.
Method 4 needs a separate feedback relay if `/joint_states` is required.
For trajectory actions instead of streamed commands, see
[Gamepad teleoperation](gamepad_teleop.md).
