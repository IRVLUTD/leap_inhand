# Frames and RViz

`uhas_sphere` is the UHAS hand reference frame. It moves rigidly with the LEAP
palm. It is a set of coordinate axes, not a sphere-shaped mesh.

## View the frames

Keep the human-tracking or UHAS controller running. From a graphical terminal:

```bash
rosrun rviz rviz -d "$(rospack find leap_ethernet)/rviz/wrist_frames.rviz"
```

You can also add `rviz:=true` when launching `joint_fetch_leap.launch` or
`uhas_fetch_leap.launch`. RViz is disabled by default because an ordinary SSH
terminal has no graphical display.

The saved view loads `/robot_description`, a TF display, and a dedicated
**UHAS Sphere Axes** display. Colors are **X red, Y green, Z blue**. In an
existing RViz session, use **Add → Axes**, then set Reference Frame to
`uhas_sphere`. Use **Move Camera** to rotate with left-drag, pan with
middle-drag, and zoom with the scroll wheel.

## Which frame does what?

| Frame | Meaning |
| --- | --- |
| `base_link` | Fetch's mobile base; RViz's default fixed frame |
| `torso_lift_link` | Root of Fetch's Cartesian arm controller |
| `wrist_roll_link` | Endpoint controlled by that arm controller |
| `palm_lower` | LEAP palm frame in the robot URDF |
| `uhas_sphere` | UHAS sphere pose attached to the palm |
| `leap_palm_center` | Older fixed URDF helper; current sphere control does not use it |

The TF chain is:

```text
base_link → … → torso_lift_link → … → wrist_roll_link → … → palm_lower → uhas_sphere
```

Both `relative` (TeleKit) and `uhas` modes publish the last transform on latched
`/tf_static`. The sphere pose comes from the installed LEAP UHAS model.
Finger-only `joints` mode and the gamepad action-server launch do not publish it.
UHAS's `hand.base_link` property names `palm_lower`, not Fetch's `base_link`.

## Human tracking: motion relative to an anchor

The relay sends `sphere_relative` XYZ and RPY. These describe the tracked MANO
sphere's motion from the pose established by `e`. At that engagement, Fetch
captures its own measured sphere position `p0` and orientation `R0`.

```text
target position    = p0 + R0 @ xyz
target orientation = R0 @ R_relative
R_relative         = Rz(yaw) @ Ry(pitch) @ Rx(roll)
```

The axes stay fixed at engagement; no manual sign flips or axis swaps are
applied. A feedback servo follows the target position and shortest orientation
error. Repeated targets hold a pose rather than commanding continuous drift.
Press `e` to reset both anchors.

## UHAS actions: velocities in the moving sphere axes

The dummy publisher and UHAS input send linear and angular velocities in
`uhas_sphere` by default. These axes rotate as the hand rotates. The optional
`twist_frame` launch argument selects another input frame. For an input frame
other than the sphere, linear velocity is interpreted at the wrist endpoint
and only the axes are rotated.

The stock Fetch joystick is separate: its arm commands use `base_link`.
The keyboard and joystick controllers were not converted to sphere control.

## Converting sphere motion to an arm command

Fetch controls the wrist origin, while sphere control refers to the sphere
center. The controller expresses velocities in `torso_lift_link` and shifts
the linear velocity to the controlled endpoint:

```text
v_wrist = v_sphere + omega × (p_wrist - p_sphere)
```

All terms above use the controller-root axes. The offset term makes rotations
happen around the sphere center. For pure translation it is zero.
Angular velocity is limited before this shift; wrist linear velocity is then
limited. Large errors may temporarily reduce tracking accuracy at those limits.
Missing or stale TF pauses the arm while valid finger commands can continue.
The Python controller reads TF messages without importing Melodic's compiled
Python 2 TF extension.

## Troubleshooting

| Symptom | Check |
| --- | --- |
| RViz cannot open an X display | Launch RViz separately in a graphical terminal; keep `rviz:=false` over SSH |
| Hand mesh missing | Expand RobotModel → Status for the exact error; try Collision Enabled if only visual meshes fail |
| `leap_description` missing | Run `rospack find leap_description` where RViz runs; meshes must exist on that machine |
| Sphere frame missing | Confirm the active controller mode is `relative` or `uhas`, and its configured sphere name is `uhas_sphere` |
| Cannot move the camera | Select Move Camera; add it through the toolbar if using an older saved config |
| Sphere looks misplaced | Inspect the active URDF mount and the installed UHAS model before changing offsets |

Useful checks:

```bash
rosparam get /fetch_leap_controller/input_mode
rosparam get /fetch_leap_controller/sphere_frame
rosrun tf tf_echo palm_lower uhas_sphere
rosrun tf tf_echo torso_lift_link uhas_sphere
rosparam get /arm_controller
```

The reported Fetch Cartesian configuration uses `root_name: torso_lift_link`
and `tip_name: wrist_roll_link`. Match the controller's `arm_base_frame` and
`arm_palm_frame` parameters to those settings if the robot configuration changes.

### Sphere placement

A shared `palm_lower` name does not prove that a processed UHAS model and the
mounted URDF use identical coordinates. A local root-frame comparison previously
failed the UHAS alignment check; inspect the active robot model if placement
needs adjustment. RViz shows the model, not a measurement of the physical mount.

You can replace the stored sphere pose in `palm_lower` by setting **both**
launch arguments `sphere_xyz:='[x,y,z]'` and `sphere_rpy:='[roll,pitch,yaw]'`.
Values are metres and fixed-axis XYZ radians. These replace the full pose.
Restart the controller and inspect the TF before resuming motion. Do not use
arbitrary sign flips to compensate for an unverified mount transform.

## TeleKit ROS interfaces

| Path | Message / purpose |
| --- | --- |
| `/leap_hand/relative_target` | JSON in `std_msgs/String`: fingers plus `sphere_relative` wrist pose |
| `/leap_hand/target_joints` | `sensor_msgs/JointState`: finger-only targets |
| `/leap_hand/state` | Measured finger feedback |
| `/arm_controller/cartesian_twist/command` | Wrist endpoint velocity in `torso_lift_link` |

Finger targets are the sixteen named URDF angles `joint_0` through `joint_15`,
in radians. No extra pi offset is applied. The receiver validates the relay
contract and request nonce, and rejects synthetic sources when sending.
Tracking age is diagnostic only; the legacy `--max-age` option has no effect.


The wire contract is maintained in the companion repository at
`uhas_python/telekit/docs/fetch_leap_protocol.md`.
