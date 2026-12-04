# Live LEAP fingers from TeleKit

TeleKit forwards its final browser joint targets for Angles, Positions and
Hybrid through SSH. The standalone receiver publishes named `JointState`
commands on `/leap_hand/target_joints`. The shared controller starts from fresh
measured joints, approaches at `startup_speed` (default 0.3 rad/s per joint),
and enables normal tracking once feedback catches up. Wrist velocity stays zero.
Position the arm and torso manually.

## Laptop

```bash
cd ~/projects/uhas_python
uv run --extra telekit --with dill python -m telekit.launch_remote \
  --ssh-target fetch@192.168.0.200 --mano-models ~/projects/mano_v1_2
```

Open http://127.0.0.1:8768 and start the browser camera. Hybrid is the default;
use `--retarget angles` or `--retarget positions` to choose another mode.
The Fetch receiver is `leap_ethernet/scripts/joint_live_receiver.py`.

## Fetch

Source the ROS environment in both terminals. Start one controller in terminal A:

```bash
conda activate uhas
cd /home/fetch/Projects/uhas
source devel/setup.bash
roslaunch leap_ethernet joint_fetch_leap.launch
```

The direct path needs ROS and NumPy, without a UHAS installation. In terminal B:

```bash
python3 src/leap_inhand/leap_ethernet/scripts/joint_live_receiver.py
```

Dry-run first: press `e` + Enter on the laptop and inspect the named positions.
Press `s`, stop the receiver, then rerun with `--send`. Press `e` again after
receiver startup. Hold your hand still during the initial approach. For a slower
approach use `startup_speed:=0.15` in the launch command. Missing or stale
feedback pauses startup. Input timeouts restart the measured-pose ramp.

`s` stops publication; the controller watchdog holds recent measured positions
within `input_timeout` (default 0.25 s), retaining torque. With stale feedback,
it leaves the last target in place. Tracking loss, stale input and receiver
restarts require a new `e`. Stop competing controllers and publishers first.

The relay and receiver accept tracking ages and arrival gaps up to 0.8 seconds
by default. Set `--max-age SECONDS` on both the laptop launcher and Fetch
receiver for a custom allowance. This permits delayed targets without changing
the controller's independent 0.25-second ROS-input watchdog.

## Interface

The complete JSON schema, examples and engagement rules are documented in
`uhas_python/telekit/docs/fetch_leap_protocol.md`.

`joint_fetch_leap.launch` selects `input_mode=joints` in the shared
controller. It accepts exactly sixteen finite absolute URDF positions in radians,
paired with all names `joint_0` through `joint_15`. Input name order may vary;
output is reordered to numeric motor order. The low-level Ethernet driver uses
that order and radians centered at motor tick 2048; no extra pi offset is added.

TeleKit includes its layer's actual `joint_names` beside `frame.hands.leap_right.q`.
The v1 relay validates and reorders these names. Packets specify
`layout=named_joint_positions`, `target=leap_right`, `units=rad`, canonical
`joint_names` and `positions`. The receiver validates nonce, tracking age and
engagement, defaults to dry-run, and rejects synthetic sources when sending.
The receiver forwards the joint targets without action conversion.

Use `/leap_hand/target_joints` for live targets; `/uhas/hand_startup_joints`
is the separate sequence-player input with its own ramp and is enabled only
in UHAS mode. Do not send live targets to the sequence startup topic.

## UHAS and sequences

`roslaunch leap_ethernet uhas_fetch_leap.launch` accepts UHAS input on
`/uhas/hand_joints`, with the same live ramp, worker, watchdog and hold behavior.
Defaults are 21 values: wrist6, encompassing10, lateral5, vectors `[0,90]`,
reference `open`. For three-vector input, use
`vector_phis_deg:='[0,45,90]' reference:=sphere` (26 values).
See [sequence playback](SEQUENCE_PLAYBACK.md). Run only one controller launch.

## Checks

From the `fetch-remote` workspace root, with NumPy and without ROS or hardware:

```bash
python3 -m unittest discover -s src/leap_inhand/leap_ethernet/tests -p 'test_*.py'
```

Tests cover controller startup and timeout recovery for both modes, the
standalone receiver, and sequence playback. Laptop transport and actual
retarget-mode checks live in `uhas_python`.
