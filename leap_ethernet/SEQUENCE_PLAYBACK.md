# Hand-only test-pack playback

`scripts/uhas_sequence_player.py` exports the supplied test-pack recordings and
publishes them to `/uhas/hand_joints` for `fetch_leap_controller.py`.
The original pack stays outside this repository. The exporter does not require
the simulation branch or change the installed UHAS package.

## Export on the local computer

Run from the `fetch-remote` workspace root, using the Python environment that
already has the current NumPy UHAS API installed:

```bash
mkdir -p src/leap_inhand/leap_ethernet/recordings
../uhas_python/.venv/bin/python src/leap_inhand/leap_ethernet/scripts/uhas_sequence_player.py export \
  ../fetch_leap_uhas_test_pack/sequences/leap_open_close_home.npz \
  src/leap_inhand/leap_ethernet/recordings/leap_open_close_home_controller.npz
```

The exporter reads the 16 named hand joints from `joint_command`, uses
`UHAS.get_uhas` to encode three encompassing vectors per finger, and writes
`controller_action` with shape `(n,26)`: six zero wrist velocities, fifteen
encompassing values, then five laterals. All original arrays are retained.
`hand_joint_command` stores reference hand targets; `controller_meta_json`
describes the additional export. Existing output files are never overwritten.

Each frame is decoded with `get_cmd` and must reconstruct the reference within
1e-5 rad. Thus the existing 15-value `UHASLayer` actions are not padded or
interpolated into a different basis. No Torch or simulator is needed.

## Check on Fetch without publishing

Copy the exported NPZ onto Fetch (or use its remote path if the output directory
is already on the SSHFS host). In Fetch's Conda `uhas` environment, from the
robot workspace root:

```bash
python3 src/leap_inhand/leap_ethernet/scripts/uhas_sequence_player.py check \
  /path/to/leap_open_close_home_controller.npz
```

This imports Fetch's installed UHAS and verifies every exported action against
the reference joints. A model/API mismatch fails before ROS is imported.

## Play on Fetch

Start the controller in three-vector mode for these 26-value recordings:

```bash
roslaunch leap_ethernet uhas_fetch_leap.launch vector_phis_deg:='[0,45,90]' reference:=sphere
```

The default launch uses two vectors for 15-value live hand actions. Run it in the same Conda UHAS environment as the
player, and stop the dummy publisher and any other input publisher. Then:

```bash
rosrun leap_ethernet uhas_sequence_player.py play \
  /path/to/leap_open_close_home_controller.npz
```

Playback checks the file again, waits for the controller on both input topics
and a new measured `/leap_hand/state` message, then moves from the measured
joint positions to the first recorded hand pose. It uses a smooth cosine ramp
with peak commanded joint speed at most 0.3 rad/s (`--startup-speed`) and a
minimum duration of three seconds (`--transition`). Larger moves automatically
take longer. Startup does not project the measured pose into UHAS, so a pose
outside its action space does not cause an initial projection jump.

Startup targets use named `JointState` messages on `/uhas/hand_startup_joints`
(`--startup-topic` on the player, `startup_topic:=...` on the launch file).
The existing controller forwards these through its normal worker and watchdog
and commands zero wrist velocity. The player never publishes directly to the
driver. This topic is intended for the player's interpolated targets; arbitrary
messages on it are forwarded as joint targets without UHAS conversion.

At the end of the ramp the player holds the first pose until fresh feedback
is within 0.1 rad in every joint (`--startup-tolerance`). The default allows
the approximately 0.082 rad steady tracking error observed on Fetch; it changes
the arrival test, not commanded positions or gains. If this does not
happen within ten seconds (`--startup-timeout`), playback fails and the
controller watchdog handles input ending. It does not begin the recording when
the hand is stalled or feedback is missing. Finite feedback with all 16 joint
names remains required; startup does not check the path for collisions.
During settling it logs the worst joint's measured position, target and error,
and lists all joints outside tolerance. The timeout includes this diagnostic;
missing feedback is identified separately. This distinguishes a small steady
tracking offset from a larger position error before adjusting arrival tolerance.
Feedback uses one persistent subscriber for the entire run, with a 0.25 s
freshness limit. Arrival requires feedback received after the ramp ends; cached
feedback from before the move cannot satisfy the arrival check.

Once the first pose is reached, playback runs at quarter speed by default;
`--speed 0.5` selects half speed. Messages are interpolated at 50 Hz using wall
time. It runs once, holds the final target for one second, then exits; the
controller watchdog handles input ending. Ctrl-C also leaves stopping/holding
to that watchdog. `--topic`, `--state-topic`, and `--rate` are available;
controller input and publisher topics must agree. Every stored recording frame
must pass the strict 1e-5 rad reconstruction check.

Wrist velocities are always zero, including when exporting the two recordings
that originally contained arm motion. Keep other wrist-command sources stopped.
The player does not replay torso/arm joint commands, reproduce the simulated
arm trajectory, or supply live human tracking. Its zero wrist commands do not
position the arm at the pack's home pose.

The pack's saved collision reports concern its original simulated trajectories.
They do not validate the real robot, the transition from its current hand pose,
or a different fixed arm configuration. The playback transition smooths startup
but does not perform collision checking.

Offline regression checks (no ROS/UHAS dependency):

```bash
python3 -m unittest discover -s src/leap_inhand/leap_ethernet/tests -p test_uhas_sequence_player.py
```
