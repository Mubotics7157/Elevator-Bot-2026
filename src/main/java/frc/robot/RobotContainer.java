// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.swerve.SwerveRequest.SwerveDriveBrake;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.auto.AutoModeSelector;
import frc.robot.commands.DriveMaintainingHeadingCommand;
import frc.robot.controlboard.ControlBoard;
import frc.robot.dashboard.ElasticDashboard;
import frc.robot.factories.AutoFactory;
import frc.robot.factories.IntakeFactory;
import frc.robot.factories.ShooterFactory;
import frc.robot.lib.rebuilt.FieldLocation;
import frc.robot.lib.util.MathHelpers;
import frc.robot.simulation.GamePieceSimulation;
import frc.robot.simulation.OpponentRobotSimulation;
import frc.robot.simulation.SimulatedRobotState;
import frc.robot.subsystems.drive.DriveConstants;
import frc.robot.subsystems.drive.DriveIOHardware;
import frc.robot.subsystems.drive.DriveIOSim;
import frc.robot.subsystems.drive.DriveSubsystem;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeIOReal;
import frc.robot.subsystems.intake.IntakeIOSim;
import frc.robot.subsystems.led.Led;
import frc.robot.subsystems.led.LedIOReal;
import frc.robot.subsystems.shooter.ShooterSetpoints;
import frc.robot.subsystems.shooter.ShootingUnit;
import frc.robot.subsystems.shooter.TurretManager;
import frc.robot.subsystems.shooter.flywheel.Flywheel;
import frc.robot.subsystems.shooter.flywheel.FlywheelConstants.FlywheelSide;
import frc.robot.subsystems.shooter.flywheel.FlywheelIOReal;
import frc.robot.subsystems.shooter.flywheel.FlywheelIOSim;
import frc.robot.subsystems.shooter.hood.Hood;
import frc.robot.subsystems.shooter.hood.HoodConstants.HoodSide;
import frc.robot.subsystems.shooter.hood.HoodIOReal;
import frc.robot.subsystems.shooter.hood.HoodIOSim;
import frc.robot.subsystems.shooter.turret.Turret;
import frc.robot.subsystems.shooter.turret.TurretConstants.TurretSide;
import frc.robot.subsystems.shooter.turret.TurretIOReal;
import frc.robot.subsystems.shooter.turret.TurretIOSim;
import frc.robot.subsystems.spindexer.Spindexer;
import frc.robot.subsystems.spindexer.SpindexerIOReal;
import frc.robot.subsystems.spindexer.SpindexerIOSim;
import frc.robot.subsystems.superstructure.Superstructure;
import frc.robot.subsystems.superstructure.Superstructure.Goal;
import frc.robot.subsystems.superstructure.SuperstructureConstants;
import frc.robot.subsystems.vision.VisionFieldPoseEstimate;
import frc.robot.subsystems.vision.VisionIO;
import frc.robot.subsystems.vision.VisionIOHardwareLimelight;
import frc.robot.subsystems.vision.VisionIOSimPhoton;
import frc.robot.subsystems.vision.VisionSubsystem;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.Consumer;

public class RobotContainer {
    private final AtomicReference<DriveSubsystem> driveForVision = new AtomicReference<>(null);
    private final ControlBoard controlBoard = ControlBoard.getInstance();
    private final SwerveDriveBrake xWheels = new SwerveDriveBrake();

    private final Consumer<VisionFieldPoseEstimate> visionEstimateConsumer =
            estimate -> {
                DriveSubsystem drive = driveForVision.get();
                if (drive != null) {
                    drive.addVisionMeasurement(estimate);
                }
            };

    private final RobotState robotState = new RobotState(visionEstimateConsumer);
    private final SimulatedRobotState simulatedRobotState =
            RobotBase.isSimulation() ? new SimulatedRobotState() : null;

    private final DriveSubsystem driveSubsystem = buildDriveSystem();
    private final VisionIO visionIO = buildVisionIO();
    private final VisionSubsystem visionSubsystem = new VisionSubsystem(visionIO, robotState);
    private final Intake intakeSubsystem = buildIntakeSystem();
    private final Spindexer spindexerSubsystem = buildSpindexerSystem();
    private final TurretManager turretManager = buildTurretManager();
    private final Superstructure superstructure = buildSuperstructure();
    private final Led ledSubsystem = buildLedSystem();

    private final ElasticDashboard dashboard = buildDashboard();

    private final DriveMaintainingHeadingCommand driveCommand =
            new DriveMaintainingHeadingCommand(
                    driveSubsystem,
                    robotState,
                    controlBoard::getThrottle,
                    controlBoard::getStrafe,
                    controlBoard::getRotation);

    private final GamePieceSimulation gamePieceSimulation;
    private final OpponentRobotSimulation opponentRobotSimulation;

    private final AutoModeSelector autoModeSelector = new AutoModeSelector(this);

    public RobotContainer() {
        // Initialize constants classes to register tunable numbers with NetworkTables
        SuperstructureConstants.init();

        driveForVision.set(driveSubsystem);
        configureBindings();
        SmartDashboard.putBoolean("Is Practice Bot", Constants.kIsPracticeBot);

        // Set up game piece simulation in sim mode
        if (RobotBase.isSimulation() && Constants.useMapleSim) {
            var mapleSimDrive = driveSubsystem.getMapleSimDrive();
            gamePieceSimulation = new GamePieceSimulation(mapleSimDrive.mapleSimDrive);

            // Wire state suppliers from subsystems
            gamePieceSimulation.setIntakingSupplier(
                    () -> superstructure.getCurrentGoal() == Goal.INTAKING);
            gamePieceSimulation.setShootingActiveSupplier(
                    () ->
                            superstructure.getCurrentGoal() == Goal.SHOOTING
                                    && spindexerSubsystem.isRunning());
            gamePieceSimulation.setLeftTurretAngleRad(
                    () -> turretManager.getLeftUnit().getTurret().getPositionRad());
            gamePieceSimulation.setLeftHoodAngleRad(
                    () -> turretManager.getLeftUnit().getHood().getAngleRad());
            gamePieceSimulation.setLeftFlywheelRPM(
                    () -> turretManager.getLeftUnit().getFlywheel().getVelocityRPM());
            gamePieceSimulation.setRightTurretAngleRad(
                    () -> turretManager.getRightUnit().getTurret().getPositionRad());
            gamePieceSimulation.setRightHoodAngleRad(
                    () -> turretManager.getRightUnit().getHood().getAngleRad());
            gamePieceSimulation.setRightFlywheelRPM(
                    () -> turretManager.getRightUnit().getFlywheel().getVelocityRPM());
            gamePieceSimulation.setIsRedAllianceSupplier(() -> robotState.isRedAlliance());

            opponentRobotSimulation = new OpponentRobotSimulation(mapleSimDrive.mapleSimDrive);
        } else {
            gamePieceSimulation = null;
            opponentRobotSimulation = null;
        }
    }

    private DriveSubsystem buildDriveSystem() {
        if (RobotBase.isSimulation()) {
            return new DriveSubsystem(
                    new DriveIOSim(
                            robotState,
                            simulatedRobotState,
                            DriveConstants.kDrivetrain.getDriveTrainConstants(),
                            DriveConstants.kDrivetrain.getModuleConstants()),
                    robotState);
        }
        return new DriveSubsystem(
                new DriveIOHardware(
                        robotState,
                        DriveConstants.kDrivetrain.getDriveTrainConstants(),
                        DriveConstants.kDrivetrain.getModuleConstants()),
                robotState);
    }

    private VisionIO buildVisionIO() {
        if (RobotBase.isSimulation()) {
            return new VisionIOSimPhoton(robotState, simulatedRobotState);
        }
        return new VisionIOHardwareLimelight(robotState);
    }

    private Intake buildIntakeSystem() {
        Intake intake;
        if (RobotBase.isSimulation()) {
            intake = new Intake(new IntakeIOSim(), robotState);
        } else {
            intake = new Intake(new IntakeIOReal(), robotState);
        }
        // Reset arm encoder to default (stowed) position on startup
        intake.resetArmEncoderToDefault();
        return intake;
    }

    private Spindexer buildSpindexerSystem() {
        if (RobotBase.isSimulation()) {
            return new Spindexer(new SpindexerIOSim());
        }
        return new Spindexer(new SpindexerIOReal());
    }

    private TurretManager buildTurretManager() {
        // Build left shooting unit (turret + hood + flywheel)
        Turret leftTurret;
        Hood leftHood;
        Flywheel leftFlywheel;

        // Build right shooting unit (turret + hood + flywheel)
        Turret rightTurret;
        Hood rightHood;
        Flywheel rightFlywheel;

        if (RobotBase.isSimulation()) {
            // Left unit simulation
            leftTurret = new Turret(new TurretIOSim(TurretSide.LEFT), robotState, TurretSide.LEFT);
            leftHood = new Hood(new HoodIOSim(HoodSide.LEFT), robotState, HoodSide.LEFT);
            leftFlywheel = new Flywheel(new FlywheelIOSim(FlywheelSide.LEFT), FlywheelSide.LEFT);

            // Right unit simulation
            rightTurret =
                    new Turret(new TurretIOSim(TurretSide.RIGHT), robotState, TurretSide.RIGHT);
            rightHood = new Hood(new HoodIOSim(HoodSide.RIGHT), robotState, HoodSide.RIGHT);
            rightFlywheel = new Flywheel(new FlywheelIOSim(FlywheelSide.RIGHT), FlywheelSide.RIGHT);
        } else {
            // Left unit hardware
            leftTurret = new Turret(new TurretIOReal(TurretSide.LEFT), robotState, TurretSide.LEFT);
            leftHood = new Hood(new HoodIOReal(HoodSide.LEFT), robotState, HoodSide.LEFT);
            leftFlywheel = new Flywheel(new FlywheelIOReal(FlywheelSide.LEFT), FlywheelSide.LEFT);

            // Right unit hardware
            rightTurret =
                    new Turret(new TurretIOReal(TurretSide.RIGHT), robotState, TurretSide.RIGHT);
            rightHood = new Hood(new HoodIOReal(HoodSide.RIGHT), robotState, HoodSide.RIGHT);
            rightFlywheel =
                    new Flywheel(new FlywheelIOReal(FlywheelSide.RIGHT), FlywheelSide.RIGHT);
        }

        // Reset encoders to default positions on startup
        // Turrets: side-specific aim zero offset (Left: -90 deg, Right: +90 deg)
        leftTurret.resetEncoderToDefault();
        rightTurret.resetEncoderToDefault();
        leftTurret.setMotionAllowedSupplier(intakeSubsystem::isTurretClear);
        rightTurret.setMotionAllowedSupplier(intakeSubsystem::isTurretClear);
        // Hoods: MIN_ANGLE_RAD (15 degrees)
        leftHood.resetEncoderToDefault();
        rightHood.resetEncoderToDefault();

        // Create complete shooting units
        ShootingUnit leftUnit =
                new ShootingUnit(leftTurret, leftHood, leftFlywheel, TurretSide.LEFT);
        ShootingUnit rightUnit =
                new ShootingUnit(rightTurret, rightHood, rightFlywheel, TurretSide.RIGHT);

        // TurretManager owns turret setpoint generation and launch mode switching.
        return new TurretManager(
                leftUnit,
                rightUnit,
                robotState,
                spindexerSubsystem::isRunning,
                intakeSubsystem::isTurretClear);
    }

    private Superstructure buildSuperstructure() {
        Superstructure superstructure =
                new Superstructure(intakeSubsystem, spindexerSubsystem, turretManager);
        superstructure.setWiggleRequestSupplier(controlBoard.getWantIntakeWiggle()::getAsBoolean);
        return superstructure;
    }

    private Led buildLedSystem() {
        return new Led(
                new LedIOReal(),
                superstructure,
                spindexerSubsystem,
                () -> {
                    var cmd = driveSubsystem.getCurrentCommand();
                    return cmd != null && cmd.getName().contains("PathfindingAutoAlign");
                });
    }

    private ElasticDashboard buildDashboard() {
        return new ElasticDashboard(robotState);
    }

    private void configureBindings() {
        driveSubsystem.setDefaultCommand(driveCommand);
        turretManager.setDefaultCommand(turretManager.createDefaultCommand());
        controlBoard.resetGyro().onTrue(Commands.runOnce(this::resetHeading));
        controlBoard.getWantToXWheels().whileTrue(driveSubsystem.applyRequest(() -> xWheels));
        controlBoard.getWantIntake().whileTrue(IntakeFactory.setIntakingCommand(superstructure));
        // POV Down: manual stow — hold to force IDLE and drive turrets to their aim zero offset.
        // If the driver presses another intake/shoot input while held, the subsystem requirement
        // cancels this command so the other input takes over.
        controlBoard
                .getWantManualStowIntake()
                .whileTrue(IntakeFactory.manualStowCommand(superstructure, turretManager));
        // A button: outtake — hold to deploy intake and reverse rollers.
        controlBoard.getWantOuttake().whileTrue(IntakeFactory.setOuttakingCommand(superstructure));
        controlBoard
                .getWantHubPathFind()
                .onTrue(
                        AutoFactory.getPathfindToShootingPositionCommand(
                                driveSubsystem,
                                robotState,
                                () -> true,
                                () -> robotState.isRedAlliance(),
                                controlBoard::getThrottle,
                                controlBoard::getStrafe));

        // Right trigger: enter SHOOTING state. Superstructure coordinates flywheel spin-up,
        // waits for adequate RPM, then runs spindexer and feeders. On release, returns to IDLE.
        controlBoard
                .getWantShoot()
                .whileTrue(ShooterFactory.shootWithTrackingCommand(superstructure, turretManager));

        // Right bumper: ferry shot — target alliance corner instead of hub, shoot like normal.
        controlBoard
                .getWantFerryShot()
                .whileTrue(ShooterFactory.ferryShotCommand(superstructure, turretManager));

        // Left trigger: full-field ferry — target alliance corner, force max hood angle and a
        // fixed flywheel RPM (~3600), then shoot. Restores hub tracking on release.
        controlBoard
                .getWantFullFieldFerry()
                .whileTrue(ShooterFactory.fullFieldFerryShotCommand(superstructure, turretManager));

        // POV Right: toggle "dumb mode" — while active, SHOOTING bypasses all tolerance
        // and setpoint gating and feeds balls immediately. Persists across shots until
        // toggled off.
        controlBoard
                .getWantToggleDumbMode()
                .onTrue(Commands.runOnce(superstructure::toggleDumbMode));

        // B button: zero both turrets (forward-facing). Releases back to hub tracking.
        controlBoard.getWantZeroTurrets().whileTrue(turretManager.createZeroTurretsCommand());

        // Back button: force both hoods to their lowest angle while held. Force-stow is handled
        // by manualStowCommand on POV Down, so there's no separate operator binding for it.
        controlBoard
                .getWantForceLowestHood()
                .whileTrue(ShooterFactory.forceLowestHoodCommand(turretManager));

        // Operator offset adjustments (X + POV = flywheel, Y + POV = hood)
        controlBoard
                .getOffsetFlywheelIncrease()
                .onTrue(Commands.runOnce(() -> ShooterSetpoints.adjustFlywheelOffset(10.0)));
        controlBoard
                .getOffsetFlywheelDecrease()
                .onTrue(Commands.runOnce(() -> ShooterSetpoints.adjustFlywheelOffset(-10.0)));
        controlBoard
                .getOffsetHoodIncrease()
                .onTrue(Commands.runOnce(() -> ShooterSetpoints.adjustHoodOffset(1.0)));
        controlBoard
                .getOffsetHoodDecrease()
                .onTrue(Commands.runOnce(() -> ShooterSetpoints.adjustHoodOffset(-1.0)));
    }

    public void resetHeading() {
        resetHeading(
                robotState.isRedAlliance()
                        ? MathHelpers.kRotation2dPi
                        : MathHelpers.kRotation2dZero);
    }

    public void resetHeading(Rotation2d heading) {
        Pose2d currentPose = robotState.getLatestFieldToRobot().getValue();
        driveSubsystem.resetOdometry(new Pose2d(currentPose.getTranslation(), heading));
    }

    public void specialHeading() {
        driveSubsystem.resetOdometry(FieldLocation.SHOOTING_NEAR.getPose(true));
    }

    public ControlBoard getControlBoard() {
        return controlBoard;
    }

    public DriveSubsystem getDriveSubsystem() {
        return driveSubsystem;
    }

    public VisionSubsystem getVisionSubsystem() {
        return visionSubsystem;
    }

    public VisionIO getVisionIO() {
        return visionIO;
    }

    public RobotState getRobotState() {
        return robotState;
    }

    public SimulatedRobotState getSimulatedRobotState() {
        return simulatedRobotState;
    }

    public Intake getIntake() {
        return intakeSubsystem;
    }

    public Spindexer getSpindexer() {
        return spindexerSubsystem;
    }

    public TurretManager getTurretManager() {
        return turretManager;
    }

    public Superstructure getSuperstructure() {
        return superstructure;
    }

    public Led getLedSubsystem() {
        return ledSubsystem;
    }

    public ElasticDashboard getDashboard() {
        return dashboard;
    }

    public GamePieceSimulation getGamePieceSimulation() {
        return gamePieceSimulation;
    }

    public OpponentRobotSimulation getOpponentRobotSimulation() {
        return opponentRobotSimulation;
    }

    public AutoModeSelector getAutoModeSelector() {
        return autoModeSelector;
    }

    public Command getAutonomousCommand() {
        return autoModeSelector.getAutonomousCommand();
    }
}
