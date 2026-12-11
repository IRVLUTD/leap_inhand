# Dummy publisher

Run an editable finger/wrist routine without TeleKit or a gamepad. It runs
once, then keeps publishing the final hand target with zero wrist velocity.

## Start the controller

[Set up the Fetch terminal](README.md#set-up-each-fetch-terminal), then run:

```bash
roslaunch leap_ethernet uhas_fetch_leap.launch reference:=sphere
```

The dummy uses **two vectors `[0,90]` and 21 values**, matching the launch's
default vector setting. The `reference:=sphere` override is required.
Stop other hand/arm command publishers and position the arm before running it.

## Run the routine

In a second prepared terminal:

```bash
rosrun leap_ethernet uhas_dummy_publisher.py
```

Edit `_routine_steps()` in [uhas_dummy_publisher.py](../scripts/uhas_dummy_publisher.py)
to choose movements. Uncomment a step to enable it, or comment it out to skip
it. Each row names a step and sets its duration, hand target and optional wrist
pulse. The default enabled rows open/curl fingers, grasp, and pulse the wrist in
both directions. The file's enabled rows determine what actually runs.

A duration override applies to an enabled row; zero skips that row:

```bash
rosrun leap_ethernet uhas_dummy_publisher.py _durations/index_curl:=4.0
```

Wrist commands use the moving `uhas_sphere` frame by default. See
[Frames and RViz](frames_and_rviz.md) for axes and rotation-center handling.
Ctrl+C ends publication; the controller watchdog stops wrist motion and holds
recent measured fingers.

## Action layout

The publisher sends `std_msgs/Float64MultiArray` on `/uhas/hand_joints`:

| Indices | Contents |
| --- | --- |
| `0:3` | Sphere-center linear velocity, m/s |
| `3:6` | Angular velocity, rad/s |
| `6:16` | Ten encompassing values: two per finger plane |
| `16:21` | Five lateral values |

Finger planes are ordered pinky, ring, middle, index, thumb. LEAP's ring finger
represents both the pinky and ring planes. Finger values are UHAS actions, not
joint angles or velocities. The publisher and controller must use the same
vector basis and reference.

The [sequence player](sequence_playback.md) instead uses three vectors and
26-value actions. Switch the controller settings when switching workflows.
