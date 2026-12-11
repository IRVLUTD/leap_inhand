# Legacy USB/serial setup

This page describes the older `leap_hand` package. For Fetch's Ethernet hand,
use one of the [current workflow guides](README.md) instead.

## View a standalone LEAP model

```bash
roslaunch leap_description visualize_robot.launch urdf_file:=leap_right.urdf
```

Use `leap_left.urdf` for the left hand. The models and meshes live in
`leap_description`.

## Start the older controller

```bash
roslaunch leap_hand leap.launch urdf_file:=leap_right.urdf
```

This loads the robot description and starts the serial hand controller. It is
separate from the OpenRB-150 Ethernet driver and uses different topic names.

| Interface | Purpose |
| --- | --- |
| `/leaphand_node/cmd_leap` | Named joint-position commands |
| `/leap_pos_vel` | Read positions and velocities |
| `/leap_pos_vel_effort` | Read positions, velocities and effort |

For example:

```bash
rosservice call /leap_pos_vel
```

The older controller updates joint states when its read services are called.
Do not assume its startup or position conventions match another LEAP driver.

## Hardware notes

Use the upstream [LEAP Hand API](https://github.com/leap-hand/LEAP_Hand_API)
for USB wiring, serial-port configuration and motor setup. Dynamixel Wizard
and the controller cannot share the same serial port at the same time.
On Linux, `/dev/serial/by-id/` can help identify a persistent device path.

For missing motors, check power, connections and motor IDs. For overload
errors, investigate self-collision or excessive load before restarting.
Current limits and PID settings depend on the particular hardware and driver;
older USB recommendations should not be copied into the Ethernet setup.

See the [repository overview](../../readme.md#credits) for attribution,
licensing and the research citation.
