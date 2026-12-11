# Human hand teleoperation

Use three terminals: one for the Fetch controller, one for laptop tracking,
and one for the Fetch receiver. TeleKit controls LEAP fingers and the arm's
sphere-relative position and orientation. Holding your hand still holds the target pose.

## 1. Fetch: controller

[Set up the Fetch terminal](README.md#set-up-each-fetch-terminal), then run:

```bash
roslaunch leap_ethernet joint_fetch_leap.launch
```

This starts the hand driver, joint-state relay, arm/hand controller and
`uhas_sphere` frame. No separate UHAS launch is needed.

| Optional change | Launch argument |
| --- | --- |
| Slower initial finger approach | `startup_speed:=0.15` (rad/s per joint) |
| Lower arm speed limits | `max_linear_speed:=0.1 max_angular_speed:=0.3` |
| Gentler arm response | Lower `arm_linear_gain` or `arm_angular_gain` from `1.0` |
| Open RViz | `rviz:=true` (requires a graphical session) |

## 2. Laptop: TeleKit

```bash
cd ~/projects/uhas_python
uv run --extra telekit --with dill python -m telekit.launch_remote \
  --ssh-target fetch@192.168.0.200 --mano-models ~/projects/mano_v1_2
```

Adjust the SSH address and model path. Open `http://127.0.0.1:8768` and start
the camera. Hybrid is the default; use `--retarget angles` or
`--retarget positions` for another hand-target method.

Enter these commands in the laptop relay terminal:

| Command | Effect |
| --- | --- |
| `s` + Enter | Stop following until the next `e` |
| `e` + Enter | Reset the position/orientation anchor and resume |
| `q` or Ctrl+C | Exit the relay |

Use `s` before starting the receiver if you want to wait before following.

## 3. Fetch: receiver

In another [prepared Fetch terminal](README.md#set-up-each-fetch-terminal):

```bash
rosrun leap_ethernet joint_live_receiver.py --send --arm
```

For a **dry run**, omit both `--send` and `--arm`. The receiver then only
prints finger positions and sphere-relative XYZ/RPY; it sends no commands.
XYZ is in metres and RPY is in radians.

Hold your hand at a comfortable starting pose, then enter `e` on the laptop
to anchor and follow. Keep still during the initial finger approach.
Re-anchor after restarting the controller.

`--arm` sends fingers and wrist together. For fingers only, launch terminal 1
with `input_mode:=joints` and omit `--arm` from the receiver command.

Tracking or connection recovery resumes automatically unless you issued `s`.
Missing wrist data stops the arm while valid fingers can continue. Finger
startup needs fresh feedback. The default 0.25-second controller watchdog
stops the arm and holds recent measured fingers when input ends; torque stays enabled.

See [Frames and RViz](frames_and_rviz.md) for the motion mapping, ROS interfaces,
and troubleshooting.
