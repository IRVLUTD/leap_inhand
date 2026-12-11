# Fetch + LEAP hand control

This repository provides the ROS packages for a LEAP hand mounted on Fetch.
It brings together the hand's robot models, hardware communication, and
controllers for finger motion and coordinated arm-and-hand control.

## System Overview

The current hardware setup connects Fetch to the LEAP hand through an
OpenRB-150 Ethernet bridge. Software on Fetch sends finger commands over UDP
to the bridge, which communicates with the hand's motors and returns feedback.
Arm motion uses Fetch's existing robot controllers.

The control tools support human hand tracking through TeleKit, Fetch gamepad
input, scripted UHAS routines, and recorded finger-motion playback. Human
tracking runs on a separate system and sends targets to a receiver on Fetch.
The Fetch controllers translate those targets into finger and arm commands.

The LEAP URDF models and meshes describe the hand for ROS and RViz. Together
with Fetch's robot model and TF frames, they provide the spatial reference
for visualization and coordinated motion.

## Packages

| Package | Purpose |
| --- | --- |
| `leap_ethernet` | Ethernet driver, Fetch controllers, TeleKit receiver, and playback tools |
| `leap_description` | LEAP URDF models and meshes |
| `leap_hand` | Older USB/serial controller; see [legacy setup](leap_ethernet/docs/legacy_usb.md) |

## Documentation

The [Ethernet setup and control guides](leap_ethernet/docs/README.md) cover
environment setup, workflow selection, launch commands, frame conventions,
and troubleshooting for the current Fetch integration. Details of the
`leap_ethernet` package live in that documentation folder.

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
