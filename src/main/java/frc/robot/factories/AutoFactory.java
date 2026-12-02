package frc.robot.factories;

import com.team254.lib.pathplanner.controllers.PPHolonomicDriveController;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.RobotState;
import frc.robot.commands.PathfindingAutoAlignCommand;
import frc.robot.lib.commands.ChezySequenceCommandGroup;
import frc.robot.lib.rebuilt.FieldLocation;
import frc.robot.subsystems.drive.DriveSubsystem;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * Factory for creating autonomous commands. Simplified for 2026 Rebuilt game (shooting game with
 * Hub, Depot, and Tower).
 */
public class AutoFactory {

    /**
     * Create a command to pathfind to a field location.
     *
     * @param driveSubsystem the drive subsystem
     * @param robotState the robot state
     * @param locationSupplier supplier for the target field location
     * @param isRedAlliance supplier for alliance color
     * @return command to pathfind to the location
     */
    public static Command getPathfindToLocationCommand(
            DriveSubsystem driveSubsystem,
            RobotState robotState,
            Supplier<FieldLocation> locationSupplier,
            BooleanSupplier isRedAlliance) {
        return getPathfindToLocationCommand(
                driveSubsystem, robotState, locationSupplier, isRedAlliance, null);
    }

    /**
     * Create a command to pathfind to a field location with optional warmup command tracking.
     *
     * @param driveSubsystem the drive subsystem
     * @param robotState the robot state
     * @param locationSupplier supplier for the target field location
     * @param isRedAlliance supplier for alliance color
     * @param warmupCommands optional list to add warmup commands to
     * @return command to pathfind to the location
     */
    public static Command getPathfindToLocationCommand(
            DriveSubsystem driveSubsystem,
            RobotState robotState,
            Supplier<FieldLocation> locationSupplier,
            BooleanSupplier isRedAlliance,
            List<PathfindingAutoAlignCommand> warmupCommands) {
        PathfindingAutoAlignCommand inner =
                new PathfindingAutoAlignCommand(
                        driveSubsystem, robotState, locationSupplier, isRedAlliance);
        if (warmupCommands != null) warmupCommands.add(inner);
        return new ChezySequenceCommandGroup(
                new InstantCommand(
                        () -> PPHolonomicDriveController.setControlPoint(Transform2d.kZero)),
                inner);
    }

    /**
     * Create a command to pathfind to a depot (game piece pickup) location.
     *
     * @param driveSubsystem the drive subsystem
     * @param robotState the robot state
     * @param isRedAlliance supplier for alliance color
     * @return command to pathfind to the depot
     */
    public static Command getPathfindToDepotCommand(
            DriveSubsystem driveSubsystem, RobotState robotState, BooleanSupplier isRedAlliance) {
        return getPathfindToLocationCommand(
                driveSubsystem, robotState, () -> FieldLocation.DEPOT, isRedAlliance);
    }

    /**
     * Create a command to pathfind to a shooting position.
     *
     * @param driveSubsystem the drive subsystem
     * @param robotState the robot state
     * @param useNearShot true for near shot, false for far shot
     * @param isRedAlliance supplier for alliance color
     * @return command to pathfind to the shooting position
     */
    public static Command getPathfindToShootingPositionCommand(
            DriveSubsystem driveSubsystem,
            RobotState robotState,
            Supplier<Boolean> useNearShot,
            BooleanSupplier isRedAlliance) {
        return getPathfindToLocationCommand(
                driveSubsystem,
                robotState,
                () -> useNearShot.get() ? FieldLocation.SHOOTING_NEAR : FieldLocation.SHOOTING_FAR,
                isRedAlliance);
    }

    /**
     * Create a command to pathfind to a shooting position with driver override support. If the
     * driver provides translation input exceeding the deadband, the command cancels itself.
     *
     * @param driveSubsystem the drive subsystem
     * @param robotState the robot state
     * @param useNearShot true for near shot, false for far shot
     * @param isRedAlliance supplier for alliance color
     * @param throttleSupplier supplier for driver throttle input
     * @param strafeSupplier supplier for driver strafe input
     * @return command to pathfind to the shooting position, cancellable by driver input
     */
    public static Command getPathfindToShootingPositionCommand(
            DriveSubsystem driveSubsystem,
            RobotState robotState,
            Supplier<Boolean> useNearShot,
            BooleanSupplier isRedAlliance,
            DoubleSupplier throttleSupplier,
            DoubleSupplier strafeSupplier) {
        Supplier<FieldLocation> locationSupplier =
                () -> useNearShot.get() ? FieldLocation.SHOOTING_NEAR : FieldLocation.SHOOTING_FAR;
        PathfindingAutoAlignCommand inner =
                new PathfindingAutoAlignCommand(
                        driveSubsystem,
                        robotState,
                        locationSupplier,
                        isRedAlliance,
                        throttleSupplier,
                        strafeSupplier);
        return new ChezySequenceCommandGroup(
                new InstantCommand(
                        () -> PPHolonomicDriveController.setControlPoint(Transform2d.kZero)),
                inner);
    }

    /**
     * Create a command to pathfind to the tower for climbing.
     *
     * @param driveSubsystem the drive subsystem
     * @param robotState the robot state
     * @param isRedAlliance supplier for alliance color
     * @return command to pathfind to the tower
     */
    public static Command getPathfindToTowerCommand(
            DriveSubsystem driveSubsystem, RobotState robotState, BooleanSupplier isRedAlliance) {
        return getPathfindToLocationCommand(
                driveSubsystem, robotState, () -> FieldLocation.TOWER, isRedAlliance);
    }
}
