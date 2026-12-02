# FRC Robot Code Template

This repository is a reusable WPILib command-based robot-code base. It keeps the logging, replay, swerve drive, vision, simulation, dashboard, controller, and path-following infrastructure while leaving robot mechanisms and autonomous routines for the next robot.

## Included framework

- **AdvantageKit** logging and replay, with structured subsystem inputs and real/simulation IO interfaces.
- **Swerve drivetrain** with Phoenix 6 hardware IO, MapleSim simulation IO, odometry, vision fusion, and heading-hold driver control.
- **Vision pipeline** with Limelight hardware and PhotonVision simulation implementations, pose filtering, and timestamped state history.
- **Autonomous tools** for Choreo trajectory loading/following, PathPlanner pathfinding, drive characterization, and a dashboard auto chooser.
- **Reusable utilities** including controller simulation, tunable numbers, command helpers, motor IO abstractions, geometry helpers, and time-interpolated state buffers.
- **Dashboard and telemetry** for robot status, field pose, drive measurements, and vision status.

Robot mechanism subsystems, game-piece simulation, game-specific field zones, custom robot models/layouts, and the previous robot's autonomous paths have been removed. Add those back as the new design is ready.

## Customize before running on the new robot

The retained hardware and field configuration files still contain example values and must be updated:

1. **Drivetrain hardware and tuning:** `src/main/java/frc/robot/subsystems/drive/TunerConstants.java` contains Phoenix 6 device IDs, module geometry, offsets, motor choices, and gains. `DriveConstants.java` contains speed and heading-controller limits. `Constants.java` contains robot mass and bumper dimensions used by simulation and path planning.
2. **Vision:** `subsystems/vision/VisionConstants.java` contains camera names and robot-to-camera transforms. Update it for the cameras and mounting locations on the new chassis; the AdvantageScope camera config is generated from this file.
3. **Field and paths:** `src/main/deploy/apriltags/` and `src/main/deploy/pathplanner/navgrid.json` are field/year data. Replace them if the new robot uses a different field. Update `pathplanner/settings.json` with the robot's module and motion configuration. Add new Choreo trajectories under `src/main/deploy/choreo/` when creating autos.
4. **Driver controls:** `controlboard/` provides Xbox mappings for drive axes, gyro reset, and X-wheel lock. Change `GamepadDriveControlBoard` and `GamepadButtonControlBoard` to match the team's controls.
5. **Robot wiring and autos:** `RobotContainer` is the composition root for subsystem construction and bindings. Add new subsystem IO implementations, subsystem classes, commands, bindings, and autonomous routines there or in their existing package locations.
6. **Robot visualization:** add the new AdvantageScope robot model under `ascopeAssets/Robot/` and adjust its component and camera config after the robot geometry is known.

The default autonomous option is **Do Nothing**. The chooser also exposes drivetrain wheel-radius, feedforward, and SysId characterization commands, plus vision calibration. Generic trajectory/pathfinding utilities are available to build new autos, but no game-specific auto is selected by default.

## Project layout

```text
src/main/java/frc/robot/
  auto/          Trajectory helpers and autonomous mode chooser
  commands/      Drive, pose alignment, and vision calibration commands
  controlboard/  Driver input interfaces and Xbox mappings
  dashboard/    Elastic/Shuffleboard status and tunable values
  factories/    Generic autonomous command factory
  lib/          Reusable motor, command, geometry, time, and zone utilities
  simulation/   Simulated drivetrain state
  subsystems/
    drive/      Swerve drivetrain and hardware/simulation IO
    vision/     Vision processing and hardware/simulation IO
  util/         Logging, timing, and dashboard helpers
src/main/deploy/
  apriltags/    AprilTag field layouts
  pathplanner/  PathPlanner robot settings and navigation grid
```

## Build and development

Requires WPILib 2026 and Java 17 or newer. Formatting uses Spotless with Google Java Format (AOSP style).

```bash
./gradlew build
./gradlew deploy
./gradlew simulateJava
./gradlew simulateJavaRelease -Preplay
./gradlew test
./gradlew spotlessApply
```

## Libraries

WPILib command framework, AdvantageKit, Phoenix 6, PathPlannerLib, ChoreoLib, PhotonVision, and MapleSim are managed through GradleRIO and `vendordeps/`.

The project retains reusable drivetrain and utility code derived from Team 254 and Mechanical Advantage open-source robot projects. See the source-file license headers for their individual terms.
