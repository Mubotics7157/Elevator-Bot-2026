// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.swerve.SwerveRequest.SwerveDriveBrake;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.auto.AutoModeSelector;
import frc.robot.commands.DriveMaintainingHeadingCommand;
import frc.robot.controlboard.ControlBoard;
import frc.robot.dashboard.ElasticDashboard;
import frc.robot.factories.IntakeFactory;
import frc.robot.simulation.SimulatedRobotState;
import frc.robot.subsystems.drive.DriveConstants;
import frc.robot.subsystems.drive.DriveIOHardware;
import frc.robot.subsystems.drive.DriveIOSim;
import frc.robot.subsystems.drive.DriveSubsystem;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorIO;
import frc.robot.subsystems.elevator.ElevatorIOReal;
import frc.robot.subsystems.elevator.ElevatorIOSim;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeIO;
import frc.robot.subsystems.intake.IntakeIOReal;
import frc.robot.subsystems.intake.IntakeIOSim;
import frc.robot.subsystems.superstructure.Superstructure;
import frc.robot.subsystems.vision.VisionFieldPoseEstimate;
import frc.robot.subsystems.vision.VisionIO;
import frc.robot.subsystems.vision.VisionIOHardwareLimelight;
import frc.robot.subsystems.vision.VisionIOSimPhoton;
import frc.robot.subsystems.vision.VisionSubsystem;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.Consumer;

/** Wires the reusable drivetrain, vision, controls, and dashboard components together. */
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
    private final Intake intake = new Intake(buildIntakeIO(), robotState);
    private final Elevator elevator = new Elevator(buildElevatorIO(), robotState);
    private final Superstructure superstructure = new Superstructure(intake, elevator);
    private final ElasticDashboard dashboard = new ElasticDashboard(robotState);
    private final DriveMaintainingHeadingCommand driveCommand =
            new DriveMaintainingHeadingCommand(
                    driveSubsystem,
                    robotState,
                    controlBoard::getThrottle,
                    controlBoard::getStrafe,
                    controlBoard::getRotation);
    private final AutoModeSelector autoModeSelector = new AutoModeSelector(this);

    public RobotContainer() {
        driveForVision.set(driveSubsystem);
        configureBindings();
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

    private IntakeIO buildIntakeIO() {
        if (RobotBase.isSimulation()) {
            return new IntakeIOSim();
        }
        return new IntakeIOReal();
    }

    private ElevatorIO buildElevatorIO() {
        if (RobotBase.isSimulation()) {
            return new ElevatorIOSim();
        }
        return new ElevatorIOReal();
    }

    private void configureBindings() {
        driveSubsystem.setDefaultCommand(driveCommand);
        controlBoard.resetGyro().onTrue(Commands.runOnce(this::resetHeading));
        controlBoard.getWantToXWheels().whileTrue(driveSubsystem.applyRequest(() -> xWheels));
        controlBoard.getWantIntake().whileTrue(IntakeFactory.setIntakingCommand(superstructure));
        controlBoard.getWantOuttake().whileTrue(IntakeFactory.setOuttakingCommand(superstructure));
        controlBoard.getWantStow().whileTrue(IntakeFactory.manualStowCommand(superstructure));
        controlBoard
                .getWantLevel1()
                .onTrue(superstructure.goToGoal(Superstructure.Goal.SCORE_LEVEL_1));
        controlBoard
                .getWantLevel2()
                .onTrue(superstructure.goToGoal(Superstructure.Goal.SCORE_LEVEL_2));
        controlBoard
                .getWantLevel3()
                .onTrue(superstructure.goToGoal(Superstructure.Goal.SCORE_LEVEL_3));
        controlBoard
                .getWantLevel4()
                .onTrue(superstructure.goToGoal(Superstructure.Goal.SCORE_LEVEL_4));
    }

    public void resetHeading() {
        resetHeading(
                robotState.isRedAlliance() ? Rotation2d.fromRadians(Math.PI) : new Rotation2d());
    }

    public void resetHeading(Rotation2d heading) {
        Pose2d currentPose = robotState.getLatestFieldToRobot().getValue();
        driveSubsystem.resetOdometry(new Pose2d(currentPose.getTranslation(), heading));
    }

    public ControlBoard getControlBoard() {
        return controlBoard;
    }

    public DriveSubsystem getDriveSubsystem() {
        return driveSubsystem;
    }

    public Intake getIntake() {
        return intake;
    }

    public Elevator getElevator() {
        return elevator;
    }

    public Superstructure getSuperstructure() {
        return superstructure;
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

    public ElasticDashboard getDashboard() {
        return dashboard;
    }

    public AutoModeSelector getAutoModeSelector() {
        return autoModeSelector;
    }

    public Command getAutonomousCommand() {
        return autoModeSelector.getAutonomousCommand();
    }
}
