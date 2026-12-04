# FRC 3476 Code Orange — 2026 (Rebuilt) Robot Code Archive

| Folder | Notes |
|---|---|
| [`Rebuilt-Roborio`](Rebuilt-Roborio/src) | In season code |
| [`Rebuilt-Systemcore`](Rebuilt-Systemcore/src) | Offseason SystemCore code |
| [`Rebuilt-Systemcore-dev`](Rebuilt-Systemcore-dev/src) | Offseason work, not run at competitions |
| [`Godzilla-Systemcore`](Godzilla-Systemcore/src) | Untested Systemcore port of 2025 offseason robot |

## Shooting on the move while following a BLine path

In autonomous the robot shoots while still driving a [BLine](https://github.com/edanliahovetsky/BLine-Lib) path. Near the end of a path, the drivetrain aims at a "virtual hub" that leads the target to account for the robot's motion, and limits speed so the shot stays makeable. See the drive and shooter subsystems and the autos.

## Generic subsystems

A small library of config-driven subsystems for position- and velocity-controlled mechanisms, heavily inspired by [Team 254's 2025 code](https://github.com/Team254/FRC-2025-Public). Each device has real, simulated and disabled implementations, so the same code runs on the robot, in simulation, or with mechanisms missing. See `lib/subsystems`.

## Per-robot configuration

One setting picks which robot the code is running on, and with it which subsystems are enabled and which CAN buses to use. Disabled subsystems are swapped for stubs automatically, so switching between the competition robot, test rigs and prototypes is a one-line change. See `config`.

## Stream Deck operator controls

The operator uses an Elgato Stream Deck instead of a second gamepad, with keys that light up to show the robot's actual state. The driver-station side is [FRC3476/StreamDeck2025](https://github.com/FRC3476/StreamDeck2025), built on [Robocubs' 2024-StreamDeck](https://github.com/Robocubs/2024-StreamDeck). See `lib/util/Controls` and `robot/humanControls`.

## MLTag AprilTag detection

Our vision coprocessors run [MLTag](https://github.com/TheJohnFogarty/photonvision/tree/apriltag-ml-experimental-sync). A YOLO model on the coprocessor's NPU first finds where AprilTags are in the frame, and the normal AprilTag decoder then runs only on those regions. That leaves headroom for higher resolution, higher frame rates and lower latency. Detections come out as ordinary PhotonVision targets, so the robot code uses standard PhotonLib with no changes. See the vision subsystem.

## Fuel ride-up recovery (SystemCore folders)

If the robot rides up onto game pieces during an autonomous path, it detects the tilt, backs off downhill, and then resumes the path. Inspired by [Team 581](https://github.com/team581/frc-2026). See the drive subsystem.

## SystemCore port

The SystemCore folders move the 2026 robot to SystemCore and the WPILib 2027 prereleases, keeping the same overall structure. They also add support for both the FIRST and NI Driver Station controller layouts.

## Credits

- [BLine](https://github.com/edanliahovetsky/BLine-Lib), by Edan Liahovetsky and Rebel Robotics (FRC 2638), is included in `lib/BLine` with our changes.
- John Fogarty for MLTag, and Team 254, Team 581, Robocubs, [AdvantageKit](https://github.com/Mechanical-Advantage/AdvantageKit) and [maple-sim](https://github.com/Shenzhen-Robotics-Alliance/maple-sim).

## License

Our code is under the BSD 3-Clause license in [`LICENSE`](LICENSE). BLine is under its own BSD 3-Clause license in [`BLine-License.md`](BLine-License.md), the copy of maple-sim in the SystemCore folders is under the MIT license in [`MapleSim-License.md`](MapleSim-License.md), and WPILib's license is in [`WPILib-License.md`](WPILib-License.md).
