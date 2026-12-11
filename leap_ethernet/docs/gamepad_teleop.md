# Gamepad teleoperation

Use Fetch's joystick controls for the arm, base, head and torso. The LEAP
bridge turns the joystick's gripper open/close commands into finger trajectories.
It does not track a human hand.

## Start the hand bridge

[Set up the Fetch terminal](README.md#set-up-each-fetch-terminal), then run:

```bash
roslaunch leap_ethernet leap_hand_action_server.launch
```

This starts the Ethernet driver, LEAP trajectory server and gripper-action
bridge. It also forwards hand feedback to `/joint_states` for RViz.
Stop the TeleKit/UHAS launch and its publishers before starting this workflow.

## Start gamepad teleop if needed

If Fetch's gamepad teleop is already running, keep using it. Otherwise, the
local Fetch package provides:

```bash
roslaunch fetch_teleop teleop.launch
```

Its defaults are a PS4 controller on `/dev/input/js0`. Use
`joy_device:=/dev/input/js1` for a different device. Do not start a second
teleop process if the robot already has one. Button mappings depend on the
joystick configuration in the Fetch teleop package.

## Adjust finger movement

The default open/close movement takes 1.5 seconds. To slow it down:

```bash
roslaunch leap_ethernet leap_hand_action_server.launch teleop_duration:=2.0
```

The bridge maps gripper opening from 0 to 0.115 metres onto its configured
closed/open LEAP poses. These metres are a gripper-command convention, not a
measurement of LEAP fingertip spacing.

| Interface | Purpose |
| --- | --- |
| `gripper_controller/gripper_action` | Receives Fetch's open/close action |
| `leap_hand_controller/follow_joint_trajectory` | Executes the resulting finger trajectory |
| `/leap_hand/cmd` | Sends finger targets to the Ethernet driver |

The stock joystick arm code still expresses commands in `base_link`; it has
not been changed to use `uhas_sphere`. The LEAP action-server launch does not
publish the sphere frame. See [Frames and RViz](frames_and_rviz.md).

For MoveIt or another source that sends finger trajectories directly, launch
with `launch_gripper_action_server:=false` to omit only the open/close bridge.
