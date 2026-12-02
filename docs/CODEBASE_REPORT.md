# Splitstream Codebase Report

**Team 7157 — Mubotics | FRC 2026**
**Report generated: February 23, 2026**

---

## Table of Contents

1. [Project Overview](#1-project-overview)
2. [Development Timeline & Chronology](#2-development-timeline--chronology)
3. [Contributors](#3-contributors)
4. [Code Size Breakdown](#4-code-size-breakdown)
5. [Architecture Deep Dive](#5-architecture-deep-dive)
6. [Subsystem Detail: Shooter Pipeline](#6-subsystem-detail-shooter-pipeline)
7. [Subsystem Detail: Vision Pipeline](#7-subsystem-detail-vision-pipeline)
8. [Subsystem Detail: Drive](#8-subsystem-detail-drive)
9. [Subsystem Detail: Superstructure & Game Piece Flow](#9-subsystem-detail-superstructure--game-piece-flow)
10. [Auto Mode System](#10-auto-mode-system)
11. [Command Structure](#11-command-structure)
12. [Build System & Dependencies](#12-build-system--dependencies)
13. [Configuration & Deploy Files](#13-configuration--deploy-files)
14. [3D Visualization & AdvantageScope](#14-3d-visualization--advantagescope)
15. [Most-Edited Files & Hotspots](#15-most-edited-files--hotspots)
16. [Key Metrics Summary](#16-key-metrics-summary)

---

## 1. Project Overview

| Metric | Value |
|--------|-------|
| Team | 7157 Mubotics |
| Robot Name | Splitstream |
| Season | FRC 2026 |
| Language | Java 17 |
| Framework | WPILib 2026 + AdvantageKit v26 |
| Based On | Team 254's 2025 architecture |
| Total Java Files | 168 |
| Total Lines of Java | ~27,500 |
| Total Tracked Files | 216 |
| Total Commits | 109 |
| Development Window | Jan 27 – Feb 23, 2026 (27 days) |

### Tech Stack

- **Motor Control:** CTRE Phoenix 6 v26.1.1 (TalonFX, CANcoder, Pigeon2)
- **Vision:** PhotonVision v2026.1.1 + Limelight (dual cameras)
- **Logging:** AdvantageKit v26.0.0 with full replay support
- **Path Planning:** PathPlanner 2026.1.2 (forked into codebase as `com.team254.lib.pathplanner`)
- **Simulation:** MapleSim v0.4.0-beta (dyn4j physics)
- **Build:** GradleRIO v2026.2.1, Gradle 8.11
- **Formatting:** Spotless with Google Java Format (AOSP style)

---

## 2. Development Timeline & Chronology

### Phase 1: Project Bootstrap — Jan 27, 2026

| Commit | Description |
|--------|-------------|
| `2e5784f` | Initial commit — project scaffold, WPILib template |
| `d376ef4` | Updated tuner constants for swerve modules |
| `6fca7ee` | Added intake subsystem (first mechanism) |
| `ce93aff` | Updated build constants |
| `9fe30d8` | Updated intake with IO pattern |
| `a79b47a` | Added spindexer/feeder function |
| `fbc1bed` | Added intake states (STOWED, DEPLOYED) |

> **7 commits** — Drive scaffold, intake, and spindexer stubs created in a single day.

### Phase 2: Infrastructure & Hardware Abstraction — Jan 28–29, 2026

| Commit | Description |
|--------|-------------|
| `fc9843b` | Uploaded 3D robot model for AdvantageScope |
| `a6ceed3` | Refactored superstructure to remove unnecessary IO layers |
| `09aeaa5` | Changed simulation configuration |
| `0790b34` | Vendor dependency updates, constants refactoring |
| `2d7d0d1` | Moved simulation-related code to dedicated package |

> **6 commits** — Established IO abstraction pattern, imported vendor deps, set up simulation.

### Phase 3: Vision & Pathfinding — Feb 1–3, 2026

| Commit | Description |
|--------|-------------|
| `c99defb` | Reorganized folder structure, updated dependencies |
| `93fb3f3` | Added pathfinding command and control board integration |
| `006d1bc` | Updated config and control board for pathfinding |
| `b3f446a` | Implemented Turret subsystem with core control logic |
| `54146a7` | **Major refactor:** TurretManager + Turret + IO class split |
| `9c85ec5` | Fixed pathfinding not allowing tracking |
| `8619b04` | Refactored pathfinding to adjust positions within obstacles |
| `1d22baa` | Updated turret code and build constants |
| `78065ed` | Updated navigation grid |
| `d098abc` | Cleaned up old 3D models |
| `d84726b` | Vision parameter tuning |
| `ceaabf3` | Changed offsets for degrees of freedom |
| `3c8f7a8` | Made navgrid more precise |
| `ec39bd7` | Added reset gyro function |

> **17 commits** — Vision pipeline established, turret targeting implemented, pathfinding integrated.

### Phase 4: Dashboard Overhaul — Feb 5–6, 2026

| Commit | Description |
|--------|-------------|
| `507e36e` | Added dashboard tabs (Competition, Drive, Intake, Spindexer, Superstructure, Turret, Vision) |
| `85a7f63` | Code formatting cleanup |
| `c2ec87a` | Updated dashboard tabs to log metrics |
| `6beb190` | **Major refactor:** Deleted 8 individual tab classes, replaced with centralized `ElasticDashboard` (+1,435 lines) |

> **4 commits** — Dashboard system built, then immediately refactored to a cleaner architecture.

### Phase 5: Shooter System Build-out — Feb 6–10, 2026

| Commit | Description |
|--------|-------------|
| `df814da` | Pitch to degrees conversion, LoggedTunableNumbers |
| `c0c3787` | Camera JSON auto-sync from code parameters |
| `5952ebb` | Updated camera positions, added 3D robot position diagram |
| `37f9d56` | Added intake command to control board |
| `4e3dbe6` | Added intaking commands with factory pattern |
| `70c77bf` | **Refactored turret** to use tunable Motion Magic/PID parameters |
| `daa090b` | **Added flywheel subsystem** (+400 lines) |
| `3f2f659` | **Added hood subsystem** (+480 lines) |
| `f4c0647` | Added InterpolatingTreeMap for shooting setpoints |
| `9ee4869` | Added setpoints and tunable numbers |
| `493f144` | Added flywheel and hood tunable numbers |
| `0f280a7` | Added flywheel/hood tuning infrastructure |

> **19 commits** — Complete shooter system (turret + hood + flywheel) implemented with setpoint interpolation.

### Phase 6: Calibration & Fine-tuning — Feb 12–13, 2026

| Commit | Description |
|--------|-------------|
| `f18a141` | Redid tuner constants |
| `76e8c4f` | Fixed limelight orientation issues |
| `aecccfa` | Updated AdvantageScope assets |
| `4ac2043` | Created dedicated Elastic utility class |
| `4ff0ee0` | Added documentation comments throughout |
| `32b8059` | Updated roll constants to use variables |
| `321d225` | Updated dashboard and tunable values |
| `1d1468d` | Changed camera positions |
| `027e6c2` | Added SysId auto routines |
| `27b733c` | Disabled all mechanisms except vision and drive (for field testing) |

> **10 commits** — Camera calibration, constant tuning, SysId routines for characterization.

### Phase 7: Shooter Finalization & Collision Avoidance — Feb 15–20, 2026

| Commit | Description |
|--------|-------------|
| `70a4c45` | Started adding collision avoidance |
| `2c894f6` | Added individual hood subsystem (standalone) |
| `f747dac` | Added individual flywheel subsystem (standalone) |
| `c7803c2` | Added ShooterUtil and shooting treemap classes |
| `fe8ff27` | **Major refactor:** Turret subsystem rewrite — improved tracking, collision avoidance removal, streamlined TurretManager |
| `29f0e51` | Centralized 3D pose logging |
| `3af0422` | Fixed turret-to-hood linkage |

> **14 commits** — Attempted collision avoidance, then simplified. Ballistics pipeline completed.

### Phase 8: Visualization & Documentation — Feb 20–23, 2026

| Commit | Description |
|--------|-------------|
| `c63cf76` | Fixed AdvantageScope camera visualization update logic |
| `7e85b64` | Updated Phoenix motor calls to typed CAN bus |
| `fd1d741` | Updated README, adjusted turret model positions |
| `ed9f8c2` | Updated 3D models for better visualization |
| `ca889cc` | Added characterization auto for shooter kV/kA |
| `86f7eef` | Added hood state push to robot for visualization |
| `0d1b050` | **Architecture change:** Phased flywheel control system |
| `d29b3e3` | Added turret iteration lookahead visualization |
| `5abf483` | Added feedforward characterization routines + tuning docs |
| `7279937` | Finalized FF characterization routines and docs |

> **17 commits** — Final push: phased flywheel architecture, full documentation, characterization suites.

### Daily Commit Frequency

```
Jan 27  ████████  7
Jan 28  ████      3
Jan 29  ████      3
Feb 01  ████████████████  12
Feb 02  ████      3
Feb 03  ██████    5
Feb 05  █████     4
Feb 06  ████████████  9
Feb 07  █████     4
Feb 08  ████████  6
Feb 10  █████████████  10
Feb 12  ██        1
Feb 13  ██████████  8
Feb 15  ███       2
Feb 18  ████████  6
Feb 20  ████████████  9
Feb 23  ██████████████████████  17
```

Peak: **Feb 23 (17 commits, 15.6%)** — final documentation and characterization push.

---

## 3. Contributors

| Author | Commits | % | Primary Focus |
|--------|--------:|--:|---------------|
| **527dj** | 80 | 73% | Subsystem implementation, turret control, shooter pipeline, dashboard |
| **Dominic Nguyen** | 15 | 14% | Project setup, pathfinding, control board, 3D models |
| **Pramit Mazumder** | 14 | 13% | Vision calibration, Phoenix 6 API, flywheel phasing, documentation |

---

## 4. Code Size Breakdown

### By Major Area

| Area | Files | Lines | % of Total |
|------|------:|------:|-----------:|
| **Team-written robot code** | 132 | 14,850 | 54% |
| **PathPlanner fork** | 49 | 11,090 | 40% |
| **LimelightHelpers (vendor)** | 1 | 1,696 | 6% |
| **Total** | **168** | **~27,500** | **100%** |

### Team-Written Code by Subsystem

| Subsystem | Files | Lines | Methods | Largest File |
|-----------|------:|------:|--------:|--------------|
| Shooter (all) | 19 | 3,090 | 187 | TurretManager.java (505) |
| Drive | 10 | 1,904 | 138 | DriveSubsystem.java (403) |
| Lib/Util | 19 | 1,778 | 236 | SimXboxController.java (274) |
| Commands | 7 | 1,380 | 47 | ShooterCommands.java (433) |
| Lib/Subsystems | 17 | 1,237 | 134 | ServoMotorSubsystem.java (338) |
| Vision | 8 | 1,075 | 60 | VisionSubsystem.java (414) |
| Robot Core | 6 | 1,012 | 106 | RobotState.java (476) |
| Spindexer | 5 | 487 | 36 | SpindexerIOReal.java (186) |
| Intake | 5 | 482 | 44 | IntakeIOReal.java (176) |
| Dashboard | 3 | 346 | 13 | ElasticDashboard.java (305) |
| Util | 2 | 307 | 26 | Elastic.java (189) |
| Simulation | 2 | 308 | 11 | MapleSimSwerveDrivetrain.java (280) |
| Factories | 3 | 235 | 13 | AutoFactory.java (114) |
| Control Board | 5 | 220 | 26 | GamepadDriveControlBoard.java (73) |
| Auto | 1 | 194 | 7 | AutoModeSelector.java (194) |
| Superstructure | 2 | 135 | 10 | Superstructure.java (123) |
| Lib/Commands | 2 | 203 | 19 | ChezySequenceCommandGroup.java (119) |
| Lib/Other | 3 | 125 | 7 | FieldLocation.java (88) |

### Shooter Subsystem File-by-File

| File | Lines | Methods | Role |
|------|------:|--------:|------|
| TurretManager.java | 505 | 29 | Master aiming coordinator |
| ShooterCommands.java | 433 | 5 | FF characterization commands |
| Flywheel.java | 279 | 19 | Phased velocity controller |
| Turret.java | 276 | 21 | Position controller |
| TurretIOReal.java | 212 | 14 | Hardware motor control |
| ShootingUnit.java | 201 | 15 | Per-turret composite |
| TurretConstants.java | 184 | 8 | Tunable parameters |
| Hood.java | 170 | 14 | Angle controller |
| FlywheelIOReal.java | 164 | 12 | Hardware motor control |
| HoodIOReal.java | 157 | 7 | Hardware motor control |
| TurretIOSim.java | 127 | 10 | Simulation |
| HoodConstants.java | 125 | 7 | Tunable parameters |
| FlywheelIOSim.java | 110 | 9 | Simulation |
| FlywheelConstants.java | 106 | 4 | Tunable parameters |
| ShooterSetpoints.java | 98 | 6 | Interpolation lookup tables |
| ShooterUtil.java | 89 | 6 | Ballistics calculations |
| HoodIOSim.java | 85 | 6 | Simulation |
| TurretIO.java | 83 | 0 | Interface + AutoLog inputs |
| FlywheelIO.java | 70 | 0 | Interface + AutoLog inputs |
| HoodIO.java | 49 | 0 | Interface + AutoLog inputs |

### PathPlanner Fork Breakdown

| Package | Files | Lines |
|---------|------:|------:|
| path | 11 | 2,762 |
| util | 9 | 1,632 |
| commands | 4 | 1,570 |
| pathfinding | 3 | 1,316 |
| trajectory | 3 | 1,253 |
| auto | 4 | 822 |
| config | 3 | 754 |
| events | 9 | 566 |
| controllers | 3 | 412 |
| **Total** | **49** | **11,087** |

### Top 15 Largest Files

| # | File | Lines | Package |
|---|------|------:|---------|
| 1 | PathPlannerPath.java | 1,888 | pathplanner |
| 2 | LimelightHelpers.java | 1,696 | lib/limelight |
| 3 | LocalADStar.java | 1,098 | pathplanner |
| 4 | PathPlannerTrajectory.java | 1,040 | pathplanner |
| 5 | SwerveSetpointGenerator.java | 781 | pathplanner |
| 6 | PathPlannerAuto.java | 713 | pathplanner |
| 7 | AutoBuilder.java | 600 | pathplanner |
| 8 | PathfindingCommand.java | 587 | pathplanner |
| 9 | TurretManager.java | 505 | shooter |
| 10 | RobotState.java | 476 | robot core |
| 11 | ShooterCommands.java | 433 | commands |
| 12 | VisionSubsystem.java | 414 | vision |
| 13 | DriveSubsystem.java | 403 | drive |
| 14 | FieldConstants.java | 402 | lib/util |
| 15 | ServoMotorSubsystem.java | 338 | lib/subsystems |

### Top 10 Most Method-Dense Files

| # | File | Methods |
|---|------|--------:|
| 1 | LimelightHelpers.java | 145 |
| 2 | RobotState.java | 56 |
| 3 | SimXboxController.java | 51 |
| 4 | FieldConstants.java | 46 |
| 5 | ServoMotorSubsystem.java | 41 |
| 6 | RobotContainer.java | 36 |
| 7 | TurretManager.java | 29 |
| 8 | TalonFXIO.java | 28 |
| 9 | DriveSubsystem.java | 28 |
| 10 | CompTunerConstants.java | 26 |

---

## 5. Architecture Deep Dive

### IO Abstraction Pattern

The project uses a **3-layer hardware abstraction** pattern (AdvantageKit / Team 254 hybrid):

```
Layer 1: IO Interface         (hardware abstraction contract)
  └── @AutoLog Inputs class   (all sensor data, auto-logged)
  └── Default control methods

Layer 2: IO Implementations
  ├── *IOReal.java             (TalonFX / CANcoder / Limelight hardware)
  └── *IOSim.java              (MapleSim / PhotonVision simulation)

Layer 3: Subsystem Class       (business logic, extends SubsystemBase)
  └── periodic(): updateInputs() → Logger.processInputs() → control logic
```

This pattern is implemented for **every mechanism**:

| Subsystem | Interface | Real | Sim |
|-----------|-----------|------|-----|
| Drive | DriveIO | DriveIOHardware | DriveIOSim |
| Intake | IntakeIO | IntakeIOReal | IntakeIOSim |
| Spindexer | SpindexerIO | SpindexerIOReal | SpindexerIOSim |
| Turret | TurretIO | TurretIOReal | TurretIOSim |
| Hood | HoodIO | HoodIOReal | HoodIOSim |
| Flywheel | FlywheelIO | FlywheelIOReal | FlywheelIOSim |
| Vision | VisionIO | VisionIOHardwareLimelight | VisionIOSimPhoton |

### Subsystem Ownership Hierarchy

```
RobotContainer (singleton)
├── DriveSubsystem
│   └── CommandSwerveDrivetrain (CTRE swerve)
├── VisionSubsystem
│   └── 2x VisionIO (cameras A & B)
├── Superstructure
│   ├── Intake
│   └── Spindexer
├── TurretManager
│   ├── ShootingUnit LEFT
│   │   ├── Turret (not SubsystemBase — managed)
│   │   ├── Hood (SubsystemBase)
│   │   └── Flywheel (SubsystemBase)
│   └── ShootingUnit RIGHT
│       ├── Turret
│       ├── Hood
│       └── Flywheel
├── ElasticDashboard
├── AutoModeSelector
├── ControlBoard
└── RobotState (singleton, shared state)
```

### RobotContainer Wiring

`RobotContainer.java` uses builder methods to select hardware vs. simulation IO:

```
buildDriveSystem()      → DriveIOHardware OR DriveIOSim
buildVisionSystem()     → VisionIOHardwareLimelight OR VisionIOSimPhoton
buildIntakeSystem()     → IntakeIOReal OR IntakeIOSim
buildSpindexerSystem()  → SpindexerIOReal OR SpindexerIOSim
buildTurretManager()    → Assembles 2 ShootingUnits (6 IO objects)
buildSuperstructure()   → Links Intake + Spindexer
buildDashboard()        → ElasticDashboard integration
```

Selection is driven by `Constants.java`:

```java
kIsPracticeBot    // MAC address detection
useMapleSim       // Simulation toggle
tuningMode        // Enable NetworkTables tunables
```

### Default Commands

```
DriveSubsystem  → DriveMaintainingHeadingCommand (joystick input)
TurretManager   → trackHub() (auto-aim at target)
```

### Control Board Bindings

```
getWantIntake()          → IntakeFactory.setIntakingCommand()
getWantManualStowIntake() → IntakeFactory.manualStowCommand()
getWantHubPathFind()     → AutoFactory.getPathfindToShootingPositionCommand()
resetGyro()              → DriveSubsystem.resetHeading()
getWantToXWheels()       → X-wheel brake pattern
getWantSpecialHeading()  → Teleport to SHOOTING_NEAR
```

---

## 6. Subsystem Detail: Shooter Pipeline

### Overview

The shooter is the most complex subsystem — **3,090 lines across 19 files with 187 methods.** It features a **dual-turret architecture** (LEFT and RIGHT shooting units), each independently aimed.

### Data Flow

```
Target Selection
  ↓
TurretManager.trackHub()  →  target supplier set
  ↓
TurretManager.periodic()
  ├── solveTargetState()         (field-relative ballistics)
  ├── Iterative TOF convergence  (3 iterations)
  ├── Robot-relative conversion
  ├── Angle unwrapping           (legal range enforcement)
  ├── TrapezoidProfile           (motion planning)
  └── Turret.setPosition()       (IO motor command)
  ↓
ShootingUnit.setDistanceSetpoint()
  ├── Hood.setAngleForDistance()      (lookup table)
  └── Flywheel.setVelocityForDistance() (lookup table)
  ↓
ShootingUnit.isReadyToShoot()  →  all 3 mechanisms at setpoint
  ↓
Spindexer.runForShooting()  →  ball fed into flywheel
```

### Targeting Pipeline (TurretManager)

**Step 1 — Field-Relative Solve:**
- Get predicted robot pose at `PRELAUNCH_LOOKAHEAD_SEC` (0.08s)
- Calculate turret field position: `robotPose + sideOffset`
- Calculate turret field velocity: `v_turret = v_robot + omega × r`

**Step 2 — Iterative Time-of-Flight Compensation (3 iterations):**
```
for i = 0..2:
    distance = dist(lookaheadPos, target)
    tof = ShooterSetpoints.getTimeOfFlightSeconds(distance)
    lookaheadPos += turretVelocity * tof
```

**Step 3 — Robot-Relative Conversion:**
```
robotRelativeAngle = fieldRelativeAngle - robotHeading
robotRelativeVelocity = fieldRelativeVelocity - robotOmega
```

**Step 4 — Angle Unwrapping:**
- TRACKING mode: ±170° legal range
- ACTIVE mode: ±178° legal range
- `unwrapToLegalRange()` finds closest valid wrapping to prevent oscillation

**Step 5 — Motion Magic Profiling:**
```
TrapezoidProfile(maxVel=18 rad/s, maxAccel=90 rad/s²)
    .calculate(dt, currentSetpoint, newGoal)
```

**Step 6 — Feedforward:**
```
ff = kV * motorVelocity + kA * motorAcceleration
motorVelocity = mechanismVelocity * TURRET_GEAR_RATIO (19.72:1)
```

### Setpoint Lookup Tables (ShooterSetpoints)

| Distance | Flywheel RPM | Hood Angle | Time of Flight |
|---------:|-------------:|-----------:|---------------:|
| 1.0 m | 3,000 | 60° | 0.18s |
| 2.0 m | 3,500 | 55° | 0.24s |
| 3.0 m | 4,000 | 45° | 0.31s |
| 5.0 m | 5,000 | 25° | 0.50s |

Values between points are linearly interpolated via `InterpolatingTreeMap`.

### Phased Flywheel Control (Flywheel.java)

The flywheel uses a **5-phase state machine** for optimal ball launch:

```
DISABLED  →  Motor stopped
    ↓ (setVelocity called)
STARTUP   →  Duty-cycle bang-bang (full power)
    ↓ (velocity >= STARTUP_READY_RPM)
IDLE      →  Torque-current bang-bang (hold speed)
    ↓ (launch trigger + velocity drop detected)
BALL      →  Constant torque-current (0.12s window)
    ↓ (after BALL_PHASE_DURATION_SEC)
RECOVERY  →  Duty-cycle bang-bang (regain speed)
    ↓ (velocity >= RECOVERY_READY_RPM)
IDLE      →  (cycle repeats)
```

### Turret Shoot States

| State | Legal Range | Position Epsilon | Description |
|-------|:-----------:|:----------------:|-------------|
| TRACKING | ±170° | 2° | Normal aiming, tighter tolerance |
| ACTIVE_SHOOTING | ±178° | 5° | Full range, looser tolerance for faster shots |

---

## 7. Subsystem Detail: Vision Pipeline

### Architecture

Two Limelight cameras feed into a single `VisionSubsystem`:

| Camera | Name | Position (X, Y, Z) | Pitch | Yaw |
|--------|------|---------------------|------:|----:|
| A | limelight-dihckle | (-0.237, +0.329, 0.201) | -15° | +135° |
| B | limelight-dihcole | (-0.237, -0.329, 0.201) | -15° | -135° |

### Data Flow

```
VisionIO.updateInputs()
  └── CameraInputs (per camera):
      ├── seesTarget
      ├── fiducialObservations[]
      ├── megatagPoseEstimate (MT1)
      ├── megatag2PoseEstimate (MT2)
      ├── Pose3d (for 3D viz)
      └── standardDeviations[] (3x3 covariance)
         ↓
VisionSubsystem.periodic()
  └── fuseEstimates():
      1. Ensure temporal ordering (newer = B)
      2. Preview older estimate → newer timestamp
      3. Inverse-variance weighting
      4. Angle-weighted heading fusion
      5. Return VisionFieldPoseEstimate
         ↓
RobotState.updateMegatagEstimate()
         ↓
visionEstimateConsumer (lambda in RobotContainer)
         ↓
DriveSubsystem.addVisionMeasurement()
  └── Kalman filter fusion with odometry
```

---

## 8. Subsystem Detail: Drive

### Configuration

| Parameter | Value |
|-----------|-------|
| Mass | 74.088 kg |
| Track Width | 0.546 m |
| Max Speed | 5.45 m/s |
| Drive Gearing | 5.143:1 |
| Motors | Kraken X60 |
| Current Limit | 60 A |

### Tuner Variants

Three sets of tuner constants for different contexts:
- `CompTunerConstants.java` (322 lines) — Competition robot
- `PracTunerConstants.java` (322 lines) — Practice robot
- `SimTunerConstants.java` (322 lines) — Simulation

Selected at runtime based on MAC address detection (`Constants.kIsPracticeBot`).

### Key Files

| File | Lines | Role |
|------|------:|------|
| DriveSubsystem.java | 403 | Swerve orchestration, odometry, vision fusion |
| CompTunerConstants.java | 322 | PID/FF constants per module |
| DriveIOHardware.java | 222 | TalonFX + CANcoder hardware interface |
| DriveViz.java | 131 | AdvantageScope swerve visualization |
| DriveIOSim.java | 104 | MapleSim swerve simulation |
| DriveConstants.java | 40 | Shared constants |
| DriveIO.java | 59 | IO interface + AutoLog inputs |
| CommandSwerveDrivetrain.java | 39 | CTRE swerve wrapper |

---

## 9. Subsystem Detail: Superstructure & Game Piece Flow

### State Machine

```
┌──────────┐     ┌──────────┐     ┌──────────┐
│   IDLE   │────▶│ INTAKING │────▶│ SHOOTING │
│          │◀────│          │     │          │
└──────────┘     └──────────┘     └──────────┘
     │                                  ▲
     │           ┌──────────┐           │
     └──────────▶│ CLIMBING │───────────┘
                 └──────────┘
```

| State | Intake Arm | Intake Roller | Spindexer |
|-------|:----------:|:-------------:|:---------:|
| IDLE | Stowed | Stopped | Stopped |
| INTAKING | Deployed | +0.8 duty | Stopped |
| SHOOTING | — | — | Running |
| CLIMBING | — | — | — |

**atGoal() tolerances:**
- Arm position: 0.1 rad
- Spindexer velocity: > 0.5 rad/s

---

## 10. Auto Mode System

### Available Modes

| Mode | Description |
|------|-------------|
| DO_NOTHING | Hold position |
| PATHFIND_TO_DEPOT | Navigate to depot |
| PATHFIND_TO_SHOOTING_POSITION | Navigate to optimal shot |
| PATHFIND_TO_TOWER | Navigate to tower |
| 6x SysId modes | Drive characterization |
| 7x FF characterization | Per-subsystem feedforward tuning |

### Starting Positions

| Position | Coordinates | Heading |
|----------|-------------|--------:|
| LEFT | (7.0, 7.0) | 180° |
| MIDDLE | (7.2, 4.0) | 180° |
| RIGHT | (7.0, 1.0) | 180° |

All positions auto-flipped for red alliance via `FlippingUtil.flipFieldPose()`.

### Field Locations

Named locations used by `FieldLocation.java`:

`DEPOT` · `SHOOTING_NEAR` · `SHOOTING_FAR` · `SHOOTING_LEFT` · `SHOOTING_RIGHT` · `TOWER` · `OUTPOST`

### Navigation Grid

- 83 x 40 grid (0.2 m resolution)
- 16.54 m x 8.07 m field
- Binary walkability mask in `navgrid.json`
- A* pathfinding via `LocalADStar`

---

## 11. Command Structure

### Command Factories

| Factory | Commands | Pattern |
|---------|----------|---------|
| IntakeFactory | `setIntakingCommand`, `manualStowCommand`, `forceStowCommand`, `setIdleCommand` | Goal-based (sets Superstructure goal) |
| AutoFactory | `getPathfindToDepot`, `getPathfindToShooting`, `getPathfindToTower` | Wraps PathfindingAutoAlignCommand |
| ShooterFactory | Characterization routines | SysId + FF characterization |

### Characterization Commands

Every mechanism has dedicated feedforward characterization:

| Command | Target | Method |
|---------|--------|--------|
| `DriveCommands.wheelRadiusCharacterization` | Drive | Wheel radius measurement |
| `DriveCommands.feedforwardCharacterization` | Drive | kS/kV/kA via torque ramp |
| `ShooterCommands.turretFeedforwardCharacterization` | Turret | Position sweep + voltage ramp |
| `ShooterCommands.hoodFeedforwardCharacterization` | Hood | Dual hood sweep |
| `ShooterCommands.flywheelFeedforwardCharacterization` | Flywheel | RPM tracking during ramp |
| `IntakeCommands.rollerFeedforwardCharacterization` | Intake roller | Torque ramp 0→35A |
| `IntakeCommands.armFeedforwardCharacterization` | Intake arm | Position sweep |
| `SpindexerCommands.wheelFeedforwardCharacterization` | Spindexer wheel | Torque ramp |
| `SpindexerCommands.feederFeedforwardCharacterization` | Feeder | Torque ramp |

---

## 12. Build System & Dependencies

### Gradle Configuration

| Setting | Value |
|---------|-------|
| GradleRIO | v2026.2.1 |
| Gradle | 8.11 |
| Java Target | JDK 17 |
| Main Class | `frc.robot.Main` |
| Max Heap | 100 MB |
| GC | Serial GC, 50ms pause limit |
| Formatting | Spotless (Google Java Format, AOSP) |

### Vendor Dependencies

| Library | Version | Purpose |
|---------|---------|---------|
| AdvantageKit | v26.0.0 | Logging, replay, @AutoLog |
| Phoenix 6 | v26.1.1 | TalonFX, CANcoder, Pigeon2 |
| PathPlannerLib | 2026.1.2 | Auto path planning |
| PhotonLib | v2026.1.1 | Vision processing |
| MapleSim | v0.4.0-beta | Physics simulation |
| WPILibNewCommands | (bundled) | Command framework |

### Custom Gradle Tasks

- `generateAscopeConfig` — Syncs AdvantageScope camera config from `VisionConstants.java`
- `replayWatch` — Launches AdvantageKit replay tool
- `BuildConstants.java` auto-generation with build date (Pacific timezone)

---

## 13. Configuration & Deploy Files

### Deploy Directory (`src/main/deploy/`)

| File | Description |
|------|-------------|
| `transition_costs.txt` | 313-line state transition cost table (20+ states, costs in seconds) |
| `apriltags/welded/2026-official.json` | Official AprilTag field layout (584 lines, translation + rotation quaternions) |
| `apriltags/andymark/2026-official.json` | AndyMark variant |
| `pathplanner/settings.json` | Robot physical config for path planner |
| `pathplanner/navgrid.json` | 83x40 navigation walkability grid |
| `pathplanner/paths/Example Path.path` | Sample autonomous path |

### Tuning Documentation (`docs/tuning/`)

Complete tuning guides exist for every subsystem:

| File | Coverage |
|------|----------|
| `drive.md` | Wheel radius characterization, FF tuning, SysId |
| `intake.md` | Roller/arm characterization, gravity FF (kG) |
| `spindexer.md` | Wheel/feeder characterization |
| `shooter-turret.md` | Turret FF, closed-loop, profile limits, field-lock, lookahead |
| `shooter-hood.md` | Hood characterization |
| `shooter-flywheel.md` | Flywheel characterization |
| `vision.md` | Camera extrinsics, pose fusion thresholds |
| `superstructure.md` | State machine coordination, transition timing |

---

## 14. 3D Visualization & AdvantageScope

### Robot Model Components

| Index | Component | Position |
|-------|-----------|----------|
| model.glb | Chassis (base) | Origin |
| model_0.glb | Turret Right | (+0.11, -0.2, -0.364) |
| model_1.glb | Turret Left | (+0.11, +0.2, -0.364) |
| model_2.glb | Intake | (-0.187, 0, -0.4) |
| model_3.glb | Hood Right | (+0.241, -0.2, -0.421) |
| model_4.glb | Hood Left | (+0.241, +0.2, -0.421) |
| model_5.step | CAD source | — |

### Visualization Pipeline

```
Subsystem.periodic()
  └── pushes position to RobotState
      └── RobotState.updateViz()
          └── Builds ComponentsPoseArray
              └── Logged via AdvantageKit
                  └── AdvantageScope renders 3D model
```

Tracked mechanism states:
- `intakeArmPositionRad`
- `leftTurretPositionRad`, `leftHoodPositionRad`
- `rightTurretPositionRad`, `rightHoodPositionRad`

### AdvantageScope Layout

Default tabs configured in `ascopeLayout.json`:
- Drive Overview
- Field (2D bird's-eye)
- Cycle Time Stats
- Joysticks
- Turn Calibration
- Max Speeds
- Console

---

## 15. Most-Edited Files & Hotspots

Files ranked by number of git commits that touched them:

| # | File | Edits | Notes |
|---|------|------:|-------|
| 1 | BuildConstants.java | 48 | Auto-generated each build |
| 2 | RobotContainer.java | 30 | Central wiring — changes with every new feature |
| 3 | ascopeAssets config.json | 18 | 3D model config, camera positions |
| 4 | TurretManager.java | 13 | Core aiming logic, heavily iterated |
| 5 | Turret.java | 12 | Position control refinement |
| 6 | TurretConstants.java | 11 | PID/FF tuning |
| 7 | VisionConstants.java | 10 | Camera calibration adjustments |
| 8 | 3D model files (.glb) | 8 each | Robot model updates |
| 9 | Robot.java | 7 | Lifecycle management |
| 10 | Hood.java | 6 | Angle control refinement |

**Key insight:** The turret system (TurretManager + Turret + TurretConstants) was touched in **36 commits** — more than any other subsystem, reflecting its complexity as the most iterated-upon feature.

---

## 16. Key Metrics Summary

```
                    SPLITSTREAM BY THE NUMBERS

    27,500  lines of Java
       168  Java source files
       109  git commits
        27  days of development
         3  contributors
         2  independent shooting units
         5  flywheel control phases
         3  turret lookahead iterations
         7  IO interface pairs (real + sim)
         9  characterization auto routines
         8  tuning documentation guides
         6  3D model components
         2  Limelight cameras
    11,087  lines of forked PathPlanner
     1,696  lines of LimelightHelpers
     3,090  lines of shooter code (largest subsystem)
        56  methods in RobotState (most method-dense team file)
       505  lines in TurretManager (largest team file)
```

---

*Report generated from commit `7279937` on branch `ma-codex`.*
