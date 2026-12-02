// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.SignalLogger;
import com.pathplanner.lib.commands.PathfindingCommand;
import com.team254.lib.pathplanner.pathfinding.Pathfinding;
import com.team254.lib.pathplanner.trajectory.PathPlannerTrajectory;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Threads;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.util.Elastic;
import frc.robot.util.HubShiftUtil;
import frc.robot.util.LoggedTracer;
import java.util.Optional;
import org.ironmaple.simulation.SimulatedArena;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;

public class Robot extends LoggedRobot {
    private static final int kRTPriority = 2;
    private static final int kNonRTPriority = 1;

    /** Check for selector changes every N loops (50 loops = ~1 second at 50 Hz). */
    private static final int kDisabledPollInterval = 50;

    private final RobotContainer robotContainer;
    private Command autonomousCommand = Commands.none();

    private int disabledLoopCounter = 0;
    private int loopOverrunCountTotal = 0;
    private boolean realtimePriorityActive = false;
    private boolean startupHeadingInitialized = false;

    public Robot() {
        Logger.recordMetadata("ProjectName", BuildConstants.MAVEN_NAME);
        Logger.recordMetadata("BuildDate", BuildConstants.BUILD_DATE);
        Logger.recordMetadata("GitSHA", BuildConstants.GIT_SHA);
        Logger.recordMetadata("GitDate", BuildConstants.GIT_DATE);
        Logger.recordMetadata("GitBranch", BuildConstants.GIT_BRANCH);
        switch (BuildConstants.DIRTY) {
            case 0 -> Logger.recordMetadata("GitDirty", "All changes committed");
            case 1 -> Logger.recordMetadata("GitDirty", "Uncomitted changes");
            default -> Logger.recordMetadata("GitDirty", "Unknown");
        }

        if (RobotBase.isReal()) {
            Logger.addDataReceiver(new WPILOGWriter());
            if (!DriverStation.isFMSAttached()) {
                Logger.addDataReceiver(new NT4Publisher());
            }
        } else if (Constants.kIsReplay) {
            setUseTiming(false);
            String logPath = LogFileUtil.findReplayLog();
            Logger.setReplaySource(new WPILOGReader(logPath));
            Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")));
        } else if (RobotBase.isSimulation()) {
            Logger.addDataReceiver(new NT4Publisher());
            Logger.addDataReceiver(new WPILOGWriter());
        }

        Logger.start();
        if (!Logger.hasReplaySource()) {
            RobotController.setTimeSource(RobotController::getFPGATime);
        }

        robotContainer = new RobotContainer();

        if (RobotBase.isSimulation()) {
            robotContainer.getDriveSubsystem().resetOdometry(new Pose2d(3, 3, new Rotation2d()));
            if (Constants.useMapleSim) {
                SimulatedArena.getInstance().resetFieldForAuto();
            }
        }

        Elastic.sendLayout();
        SmartDashboard.putData("Command Scheduler", CommandScheduler.getInstance());
        SignalLogger.enableAutoLogging(false);

        // Warm PathPlanner pathfinding.
        CommandScheduler.getInstance().schedule(PathfindingCommand.warmupCommand());
    }

    @Override
    public void robotPeriodic() {
        long loopStartUs = RobotController.getFPGATime();
        LoggedTracer.reset();
        boolean enabled = DriverStation.isEnabled();

        if (enabled && !realtimePriorityActive) {
            Threads.setCurrentThreadPriority(true, kRTPriority);
            realtimePriorityActive = true;
        }

        CommandScheduler.getInstance().run();
        LoggedTracer.record("Commands");

        initializeHeadingOnce();

        if (RobotBase.isSimulation() && robotContainer.getGamePieceSimulation() != null) {
            robotContainer.getGamePieceSimulation().update();
        }

        if (RobotBase.isSimulation() && robotContainer.getOpponentRobotSimulation() != null) {
            // robotContainer.getOpponentRobotSimulation().update();
        }
        LoggedTracer.record("Simulation");

        robotContainer.getRobotState().updateLogger();
        robotContainer.getRobotState().updateViz();
        LoggedTracer.record("RobotState");

        robotContainer.getDashboard().update();
        Logger.recordOutput("HubShift/Official", HubShiftUtil.getOfficialShiftInfo().toString());
        Logger.recordOutput("HubShift/Shifted", HubShiftUtil.getShiftedShiftInfo().toString());
        LoggedTracer.record("Dashboard");

        if (realtimePriorityActive) {
            Threads.setCurrentThreadPriority(false, kNonRTPriority);
            realtimePriorityActive = false;
        }
        long loopEndUs = RobotController.getFPGATime();

        // Single-cycle loop timing instrumentation
        double loopTimeSec = (loopEndUs - loopStartUs) / 1.0e6;
        boolean overrunThisLoop = loopTimeSec > 0.020;
        if (overrunThisLoop) {
            loopOverrunCountTotal++;
        }

        Logger.recordOutput("LoopTiming/OverrunThisLoop", overrunThisLoop);
        Logger.recordOutput("LoopTiming/OverrunCountTotal", loopOverrunCountTotal);
        Logger.recordOutput("LoopTiming/LoopTimeSec", loopTimeSec);
        Logger.recordOutput("LoopTiming/LoopTimeMs", loopTimeSec * 1000.0);
        LoggedTracer.record("RobotPeriodic");
    }

    @Override
    public void disabledInit() {
        Pathfinding.ensureInitialized();
        Pathfinding.setTeleopObstacles();
        Pathfinding.enableCaching();
        Pathfinding.setCacheDistanceToleranceMeters(0.0);

        robotContainer
                .getDriveSubsystem()
                .getController()
                .accept(PathPlannerTrajectory.makeStayInPlaceTrajectory());

        // Force regeneration on first disabledPeriodic pass
        robotContainer.getAutoModeSelector().invalidateCache();
        disabledLoopCounter = kDisabledPollInterval;
    }

    @Override
    public void disabledPeriodic() {
        // Poll selectors every ~1 second to avoid unnecessary work each loop
        disabledLoopCounter++;
        if (disabledLoopCounter < kDisabledPollInterval) {
            return;
        }
        disabledLoopCounter = 0;

        if (!robotContainer.getAutoModeSelector().haveSelectionsChanged()) {
            return;
        }

        // Regenerate the full auto command while disabled so autonomousInit is instant
        autonomousCommand = robotContainer.getAutonomousCommand();
        Logger.recordOutput("Auto/RegeneratedTimestamp", Timer.getFPGATimestamp());
        Logger.recordOutput(
                "Auto/RegeneratedCommand",
                autonomousCommand != null ? autonomousCommand.getName() : "null");

        // Log the auto starting pose for dashboard consumers without changing teleop heading.
        Optional<Pose2d> startingPose =
                robotContainer
                        .getAutoModeSelector()
                        .getModularStartPose(() -> robotContainer.getRobotState().isRedAlliance());
        if (startingPose.isPresent()) {
            Logger.recordOutput("Auto/StartingPose", startingPose.get());
        }

        SmartDashboard.putBoolean("Auto/CommandReady", autonomousCommand != null);
    }

    @Override
    public void autonomousInit() {
        robotContainer.getRobotState().setAutoStartTime(Timer.getFPGATimestamp());

        // Reset odometry one final time to the auto starting pose
        Optional<Pose2d> startingPose =
                robotContainer
                        .getAutoModeSelector()
                        .getModularStartPose(() -> robotContainer.getRobotState().isRedAlliance());
        startingPose.ifPresent(robotContainer.getDriveSubsystem()::resetOdometry);

        // The command was pre-built during disabledPeriodic — just schedule it
        if (autonomousCommand != null) {
            CommandScheduler.getInstance().schedule(autonomousCommand);
        }
    }

    @Override
    public void teleopInit() {
        autonomousCommand.cancel();
        // Revert auto's forced dumb mode so teleop starts with normal tolerance gating.
        robotContainer.getSuperstructure().setDumbModeEnabled(false);
        HubShiftUtil.initialize();
    }

    @Override
    public void testInit() {
        CommandScheduler.getInstance().cancelAll();
    }

    private void initializeHeadingOnce() {
        if (startupHeadingInitialized || DriverStation.getAlliance().isEmpty()) {
            return;
        }

        robotContainer.resetHeading();
        startupHeadingInitialized = true;
        Logger.recordOutput("Drive/StartupHeadingInitialized", true);
    }
}
