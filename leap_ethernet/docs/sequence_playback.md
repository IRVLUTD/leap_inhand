# Sequence playback

Play exported finger-motion recordings through the shared controller. Playback
moves the fingers only: arm and torso motion from the original recording is
not replayed. Position the arm before starting.

## Play an existing export

[Set up the Fetch terminal](README.md#set-up-each-fetch-terminal). The controller
must use **three vectors `[0,45,90]` and 26-value actions**:

```bash
roslaunch leap_ethernet uhas_fetch_leap.launch vector_phis_deg:='[0,45,90]' reference:=sphere
```

In a second prepared terminal, check the export without sending commands:

```bash
rosrun leap_ethernet uhas_sequence_player.py check \
  /path/to/leap_open_close_home_controller.npz
```

Then play it:

```bash
rosrun leap_ethernet uhas_sequence_player.py play \
  /path/to/leap_open_close_home_controller.npz
```

Replace the path with your exported recording. Generated exports can be kept in
`leap_ethernet/recordings/`; these files are ignored by Git and are not bundled
with a fresh checkout. Stop the dummy publisher and other command sources
before playback. The check command loads UHAS and validates the file without
importing ROS.

## What happens during playback

1. The player validates the file and waits for the controller and fresh feedback.
2. It slowly moves from measured fingers to the first recorded pose.
3. It waits until fresh feedback is within 0.1 rad of every target joint.
4. It plays once at quarter speed, holds the last pose for one second, and exits.

The initial approach takes at least three seconds and limits peak joint speed
to 0.3 rad/s. Larger changes take longer. If feedback does not reach the first
pose within the settling timeout, playback stops before starting the recording.
The controller watchdog handles input ending or Ctrl+C.

| Option | Default | Purpose |
| --- | --- | --- |
| `--speed` | `0.25` | Playback speed; `0.5` is half speed |
| `--transition` | `3.0` s | Minimum initial approach duration |
| `--startup-speed` | `0.3` rad/s | Maximum initial finger speed |
| `--startup-tolerance` | `0.1` rad | Required measured alignment |
| `--startup-timeout` | `10.0` s | Time allowed to settle after the approach |
| `--rate` | `50.0` Hz | Publication rate |

The 0.1 rad tolerance allows a small steady tracking error; it does not change
the target or motor gains. Startup diagnostics name joints outside tolerance.
Feedback must be recent and received after the approach ends.
The approach is interpolated, not collision-planned. Collision reports saved
by a simulator do not validate the real robot or this startup movement.

## Export another test-pack recording

Run from the `fetch-remote` workspace root on the computer with the original
recording and current NumPy UHAS API installed:

```bash
mkdir -p src/leap_inhand/leap_ethernet/recordings
../uhas_python/.venv/bin/python src/leap_inhand/leap_ethernet/scripts/uhas_sequence_player.py export \
  ../fetch_leap_uhas_test_pack/sequences/leap_open_close_home.npz \
  src/leap_inhand/leap_ethernet/recordings/leap_open_close_home_controller.npz
```

Adjust the Python and input paths to your installation. Copy the export onto
Fetch, then check and play it as above. Existing output files are not overwritten.

The exporter reads the sixteen hand joints from `joint_command`, encodes them
with UHAS, and adds:

| Array | Contents |
| --- | --- |
| `controller_action` | 26 values per frame: six zero wrist velocities, fifteen encompassing values, five lateral values |
| `hand_joint_command` | Reference finger joint targets |
| `controller_meta_json` | Export metadata |

Original arrays are retained. Every encoded frame must decode back to its
reference joints within `1e-5` rad, both at export and when checked on Fetch.
This detects a model/API mismatch before playback. No Torch or simulator is
required for exporting or playing the file.

Startup uses `/uhas/hand_startup_joints` for interpolated named joint targets;
playback uses `/uhas/hand_joints` for UHAS actions. Both pass through the shared
controller and watchdog. All wrist velocities are zero, including exports of
recordings that originally contained wrist motion.

See [tests](../tests/README.md) for the offline regression command.
