# Elevator Bot 2026

WPILib command-based robot code for a swerve-drive robot with a two-motor multistage elevator and an intake/scoring assembly mounted on the elevator. The intake pivots between stowed and deployed positions and has two roller motors, one on each side.

The repository includes real-robot and simulation IO for the drivetrain, elevator, and intake. AdvantageKit records subsystem inputs and outputs. The project also retains vision and autonomous infrastructure, but it does not include a game-specific autonomous routine.

## Robot controls

The default driver controller is an Xbox controller on port 0 (`Constants.kDriveGamepadPort`). The current bindings are:

| Input | Action |
| --- | --- |
| Left stick | Field-relative translation |
| Right stick X | Rotation / heading control |
| Left bumper (hold) | Deploy intake and run rollers inward; elevator returns to stow |
| Right bumper (hold) | Run rollers outward; releasing returns to the previous goal |
| B (hold) | Stow intake and elevator |
| D-pad down / left / right / up | Select scoring levels 1 / 2 / 3 / 4 |
| X | Reset gyro heading (with Start released) |
| Start (hold) | X-wheel drive lock |

Selecting a scoring level deploys the intake and moves the elevator to that level with the rollers stopped. Outtake temporarily runs the rollers outward and restores the selected goal when released.

## Architecture

`RobotContainer` constructs the subsystems and binds controller inputs. Mechanisms follow an IO boundary so their control logic can run against hardware or simulation implementations:

- `subsystems/drive/` — Phoenix 6 swerve drivetrain and simulation integration.
- `subsystems/elevator/` — elevator presets, two TalonFX motors (leader and follower), soft limits, Motion Magic control, telemetry, and `ElevatorSim`.
- `subsystems/intake/` — pivot and roller control, each with a leader and follower motor, plus simulation.
- `subsystems/superstructure/` — coordinates elevator height, intake angle, and roller behavior.
- `subsystems/vision/` — Limelight hardware and PhotonVision simulation implementations.
- `controlboard/` — controller interfaces and current Xbox mapping.
- `auto/` and `commands/` — reusable autonomous, drive, alignment, and calibration infrastructure.

## Hardware configuration and bring-up

**This code has not been validated on the assembled robot and is not ready for competition until the hardware configuration and mechanism calibration below are verified.** Several values remain examples or have TODOs. In particular:

1. Replace and verify drivetrain CAN IDs, CAN bus, module locations, encoder offsets, motor and encoder direction, gearing, wheel radius, gains, current limits, and speed limits in `subsystems/drive/TunerConstants.java` and `DriveConstants.java`.
2. Replace the example robot mass, moment of inertia, center-of-gravity height, bumper dimensions, and drive motor count in `Constants.java` with measured values.
3. Verify elevator and intake CAN IDs, bus names, gear ratios, stage multiplier, drum radius, follower directions, and motor inversion against the actual wiring and mechanism.
4. Establish reliable elevator and intake encoder zeroing before enabling closed-loop motion. The code exposes encoder reset methods, but it does not perform automatic homing at startup or define a limit-switch/absolute-sensor homing path.
5. With the robot safely supported and outputs limited, verify motor direction, sensor direction, current limits, soft limits, maximum travel, scoring heights, pivot endpoints, and motion profiles. Tune gains and roller speed on the robot.
6. Confirm controller bindings, disabled behavior, brownout behavior, and emergency stop behavior with the assembled robot and driver station.

Do not rely on software soft limits until sensor zero and direction have been verified. Elevator height presets and intake positions are in `subsystems/elevator/ElevatorConstants.java` and `subsystems/intake/IntakeConstants.java`; their TODOs identify values that need robot-side verification or tuning.

Vision camera names and transforms are in `subsystems/vision/VisionConstants.java`. The AdvantageScope camera configuration is generated from those values. The AprilTag layouts and PathPlanner settings under `src/main/deploy/` are field-specific and should be checked for the season and robot configuration.

## Build and development

Requires WPILib 2026 and Java 17 or newer. The project uses GradleRIO and Spotless with Google Java Format (AOSP style).

```bash
./gradlew compileJava
./gradlew spotlessCheck
./gradlew test
./gradlew spotlessApply
./gradlew deploy
./gradlew simulateJava
./gradlew simulateJavaRelease -Preplay
```

At the time of this README update, `compileJava` and Spotless pass. Gradle reports `test` as `NO-SOURCE`; automated tests have not been added. A successful build does not verify CAN wiring, encoder zero, motor directions, mechanism limits, or real-robot tuning.

## Libraries

WPILib command framework, AdvantageKit, Phoenix 6, PathPlannerLib, ChoreoLib, PhotonVision, and MapleSim are managed through GradleRIO and `vendordeps/`.
