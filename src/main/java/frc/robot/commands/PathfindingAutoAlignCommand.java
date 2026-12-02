package frc.robot.commands;

import com.team254.lib.pathplanner.auto.AutoBuilder;
import com.team254.lib.pathplanner.path.GoalEndState;
import com.team254.lib.pathplanner.path.IdealStartingState;
import com.team254.lib.pathplanner.path.PathConstraints;
import com.team254.lib.pathplanner.path.PathPlannerPath;
import com.team254.lib.pathplanner.pathfinding.Pathfinding;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotState;
import frc.robot.lib.rebuilt.FieldLocation;
import frc.robot.subsystems.drive.DriveConstants;
import frc.robot.subsystems.drive.DriveSubsystem;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

/**
 * Simplified pathfinding command for 2026 Rebuilt game. Pathfinds to a target FieldLocation using
 * the PathPlanner pathfinding system.
 */
public class PathfindingAutoAlignCommand extends Command {
    private final RobotState robotState;
    private final Supplier<FieldLocation> locationSupplier;
    private final BooleanSupplier isRedAlliance;
    private final DoubleSupplier throttleSupplier;
    private final DoubleSupplier strafeSupplier;

    private static final double kDriverOverrideDeadband = 0.15;
    private static final double kPathfindSpeedScalingFactor = 0.8;
    private static final double kPathfindAccelScalingFactor = 0.8;
    private static final double kPathfindYAccelScalingFactor = 0.4;
    private static final double kPathfindAngularScalingFactor = 0.8;

    /** Path constraints for pathfinding. Public for use by ModularAutoBuilder warmup. */
    public static final PathConstraints pathfindConstraints =
            new PathConstraints(
                    DriveConstants.kDriveMaxSpeed * kPathfindSpeedScalingFactor,
                    DriveConstants.kMaxAccelerationMetersPerSecondSquared
                            * kPathfindAccelScalingFactor,
                    DriveConstants.kDriveMaxAngularRate * kPathfindAngularScalingFactor,
                    DriveConstants.kMaxAngularSpeedRadiansPerSecondSquared
                            * kPathfindAngularScalingFactor,
                    DriveConstants.kMaxXAccelerationMetersPerSecondSquared
                            * kPathfindAccelScalingFactor,
                    DriveConstants.kMaxYAccelerationMetersPerSecondSquared
                            * kPathfindYAccelScalingFactor);

    private Command innerCommand;

    /**
     * Create a new PathfindingAutoAlignCommand.
     *
     * @param driveSubsystem the drive subsystem
     * @param robotState the robot state
     * @param locationSupplier supplier for the target field location
     * @param isRedAlliance supplier for alliance color
     */
    public PathfindingAutoAlignCommand(
            DriveSubsystem driveSubsystem,
            RobotState robotState,
            Supplier<FieldLocation> locationSupplier,
            BooleanSupplier isRedAlliance) {
        this(driveSubsystem, robotState, locationSupplier, isRedAlliance, () -> 0.0, () -> 0.0);
    }

    /**
     * Create a new PathfindingAutoAlignCommand with driver override support.
     *
     * @param driveSubsystem the drive subsystem
     * @param robotState the robot state
     * @param locationSupplier supplier for the target field location
     * @param isRedAlliance supplier for alliance color
     * @param throttleSupplier supplier for driver throttle input (for driver override cancellation)
     * @param strafeSupplier supplier for driver strafe input (for driver override cancellation)
     */
    public PathfindingAutoAlignCommand(
            DriveSubsystem driveSubsystem,
            RobotState robotState,
            Supplier<FieldLocation> locationSupplier,
            BooleanSupplier isRedAlliance,
            DoubleSupplier throttleSupplier,
            DoubleSupplier strafeSupplier) {
        this.robotState = robotState;
        this.locationSupplier = locationSupplier;
        this.isRedAlliance = isRedAlliance;
        this.throttleSupplier = throttleSupplier;
        this.strafeSupplier = strafeSupplier;
        addRequirements(driveSubsystem);
    }

    private Pose2d getTargetPose() {
        FieldLocation location = locationSupplier.get();
        return location.getPose(isRedAlliance.getAsBoolean());
    }

    @Override
    public void initialize() {
        Logger.recordOutput(
                "PathfindingAutoAlignCommand/Initialize", "Starting auto-align command");
        Logger.recordOutput("AutoScore/StartTime", Timer.getFPGATimestamp());

        Pose2d targetPose = getTargetPose();
        Logger.recordOutput("PathfindingAutoAlignCommand/TargetPose", targetPose);

        innerCommand = AutoBuilder.pathfindToPose(targetPose, pathfindConstraints);
        innerCommand.initialize();
    }

    @Override
    public void execute() {
        if (innerCommand != null && !innerCommand.isFinished()) {
            innerCommand.execute();
        }
    }

    private boolean isDriverOverriding() {
        double throttle = Math.abs(throttleSupplier.getAsDouble());
        double strafe = Math.abs(strafeSupplier.getAsDouble());
        return Math.hypot(throttle, strafe) > kDriverOverrideDeadband;
    }

    @Override
    public boolean isFinished() {
        if (isDriverOverriding()) {
            Logger.recordOutput(
                    "PathfindingAutoAlignCommand/End", "Driver override detected, cancelling.");
            return true;
        }
        return innerCommand == null || innerCommand.isFinished();
    }

    @Override
    public void end(boolean interrupted) {
        if (innerCommand == null) return;

        boolean innerFinished = innerCommand.isFinished();
        if (interrupted || !innerFinished) {
            Logger.recordOutput(
                    "PathfindingAutoAlignCommand/End", "Interrupted! Cancelling inner command.");
            innerCommand.end(true);
        } else {
            innerCommand.end(false);
            Logger.recordOutput("PathfindingAutoAlignCommand/End", "Finished successfully.");
        }
    }

    /**
     * Warmup command for pre-computing pathfinding. Used to warm up the pathfinding system before
     * autonomous.
     */
    public static class WarmupCommand extends Command {
        Pose2d start;
        PathPlannerPath joinPath;
        Pose2d endPose;
        PathConstraints constraints;

        public WarmupCommand(Pose2d start, PathPlannerPath joinPath, PathConstraints constraints) {
            this.start = start;
            this.joinPath = joinPath;
            endPose = joinPath.getPathPoses().get(joinPath.getPathPoses().size() - 1);
            this.constraints = constraints;
            Pathfinding.ensureInitialized();
        }

        public WarmupCommand(Pose2d start, Pose2d endPose, PathConstraints constraints) {
            this.start = start;
            this.joinPath = null;
            this.endPose = endPose;
            this.constraints = constraints;
            Pathfinding.ensureInitialized();
        }

        public Pose2d getFinalPose() {
            return endPose;
        }

        @Override
        public void initialize() {
            if (joinPath != null) {
                Pathfinding.setProblem(start, joinPath, Translation2d.kZero, constraints);
            } else {
                Pathfinding.setProblem(start, endPose, Translation2d.kZero, constraints);
            }
        }

        @Override
        public boolean isFinished() {
            return Pathfinding.isNewPathAvailable();
        }

        @Override
        public void end(boolean interrupted) {
            if (interrupted) {
                System.out.println("[PathfindingAutoAlignCommand.WarmupCommand] INTERRUPTED");
            } else {
                System.out.println(
                        "[PathfindingAutoAlignCommand.WarmupCommand] Warmup from pose "
                                + start
                                + " to "
                                + endPose
                                + " finished");
            }
        }
    }

    /**
     * Get a warmup command for pre-computing pathfinding from a starting pose.
     *
     * @param start the starting pose
     * @return a warmup command
     */
    public WarmupCommand getWarmupCommand(Pose2d start) {
        Pose2d targetPose = getTargetPose();
        return new WarmupCommand(start, targetPose, pathfindConstraints);
    }

    /**
     * Build a simple join path between two poses.
     *
     * @param startPose the starting pose
     * @param endPose the ending pose
     * @return a PathPlannerPath connecting the poses
     */
    public static PathPlannerPath buildSimpleJoinPath(Pose2d startPose, Pose2d endPose) {
        return new PathPlannerPath(
                PathPlannerPath.waypointsFromPoses(startPose, endPose),
                pathfindConstraints,
                new IdealStartingState(0.0, startPose.getRotation()),
                new GoalEndState(0.0, endPose.getRotation()));
    }
}
