# Fetch + LEAP hand control

This repository connects Fetch to a LEAP hand through an OpenRB-150 Ethernet
bridge. Choose one of the four workflows below.

| I want to… | Guide |
| --- | --- |
| Control the fingers and arm by tracking my hand | [Human hand teleoperation](leap_ethernet/docs/human_teleop.md) |
| Use Fetch's gamepad controls | [Gamepad teleoperation](leap_ethernet/docs/gamepad_teleop.md) |
| Run an editable test routine | [Dummy publisher](leap_ethernet/docs/dummy_publisher.md) |
| Play a saved finger-motion recording | [Sequence playback](leap_ethernet/docs/sequence_playback.md) |
| Inspect the sphere frame and arm axes | [Frames and RViz](leap_ethernet/docs/frames_and_rviz.md) |

Start with [setup and workflow selection](leap_ethernet/docs/README.md).
Run only one hand-driver/controller launch at a time: each workflow starts the
hardware it needs.

## Packages

| Package | Purpose |
| --- | --- |
| `leap_ethernet` | Ethernet driver, Fetch controllers, TeleKit receiver, and playback tools |
| `leap_description` | LEAP URDF models and meshes |
| `leap_hand` | Older USB/serial controller; see [legacy setup](leap_ethernet/docs/legacy_usb.md) |

Inside `leap_ethernet`:

| Directory | Contents |
| --- | --- |
| `docs/` | Setup, workflow guides, and frame reference |
| `launch/` | ROS launch files |
| `scripts/` | Runtime commands and ROS nodes |
| `src/` | UDP client, wrist servo and TF helpers |
| `rviz/` | RViz view configuration |
| `recordings/` | Exported playback files |
| `leap_hand_bridge/` | OpenRB-150 firmware source |
| `tests/` | [Offline tests and manual checks](leap_ethernet/tests/README.md) |

## Credits

Based on the [LEAP Hand API](https://github.com/leap-hand/LEAP_Hand_API), with
changes for Fetch integration and Ethernet control. See [LICENSE](LICENSE).
For upstream CAD licensing and hardware information, consult the original project.

If you use LEAP Hand in research, cite:

```bibtex
@article{shaw2023leaphand,
  title={LEAP Hand: Low-Cost, Efficient, and Anthropomorphic Hand for Robot Learning},
  author={Shaw, Kenneth and Agarwal, Ananye and Pathak, Deepak},
  journal={Robotics: Science and Systems (RSS)},
  year={2023}
}
```
