# LEAP Ethernet setup and control guides

[Repository overview](../../readme.md)

## Set up each Fetch terminal

Use the Python 3 environment containing ROS and UHAS. The examples use the
existing `uhas` Conda environment and robot workspace; adjust paths if needed.

```bash
conda activate uhas
cd /home/fetch/Projects/uhas
source devel/setup.bash
```

The workspace must be built and the OpenRB-150 reachable at its configured IP
(default `10.42.42.50:8888`). Fetch's normal robot controllers and robot TF
must already be running. The `leap_description` meshes must be available on
the machine running RViz.

Human tracking, the dummy publisher, and sequence playback need UHAS and NumPy
on Fetch. The gamepad hand-action bridge does not use UHAS. The TeleKit receiver
can validate packets in dry-run without ROS or UHAS.

## Use your own command source

See [Commanding the hand and arm](command_interfaces.md) to start listeners
without a teleoperation or playback process. It covers four interfaces with
launch commands, message layouts, feedback, and timeout behavior.

## Choose a workflow

| Workflow | Start this hand/controller launch | Then start |
| --- | --- | --- |
| [Human tracking](human_teleop.md) | `joint_fetch_leap.launch` | Laptop TeleKit and Fetch receiver |
| [Gamepad](gamepad_teleop.md) | `leap_hand_action_server.launch` | Fetch gamepad teleop, if not already running |
| [Dummy routine](dummy_publisher.md) | `uhas_fetch_leap.launch reference:=sphere` | `uhas_dummy_publisher.py` |
| [Recorded fingers](sequence_playback.md) | `uhas_fetch_leap.launch vector_phis_deg:='[0,45,90]' reference:=sphere` | `uhas_sequence_player.py play …` |

Start one row at a time. Stop its publishers and launch before switching.
Do not run the separate `leap_ethernet.launch` alongside these launches: they
already include that driver. Position the arm and torso before starting hand
tracking, the dummy routine, or playback; none automatically moves to a ready pose.

RViz is off by default so launches work over SSH. Open it separately from a
graphical terminal, or add `rviz:=true` to the human-tracking or UHAS launch.
See [Frames and RViz](frames_and_rviz.md).

## Package layout

Paths below are relative to `leap_ethernet/`.

| Directory | Contents |
| --- | --- |
| `docs/` | Setup, workflow guides, and frame reference |
| `launch/` | ROS launch files |
| `scripts/` | Runtime commands and ROS nodes |
| `src/` | UDP client, wrist servo and TF helpers |
| `rviz/` | RViz view configuration |
| `recordings/` | Exported playback files |
| `leap_hand_bridge/` | OpenRB-150 firmware source |
| `tests/` | [Offline tests and manual checks](../tests/README.md) |

## More information

- [Tests](../tests/README.md): offline regression suite and manual hardware checks.
- [Legacy USB/serial setup](legacy_usb.md): the older `leap_hand` package.
- `rosrun leap_ethernet leap_ethernet_reboot.py --help`: board and motor recovery options.
