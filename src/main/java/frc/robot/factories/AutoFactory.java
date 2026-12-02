package frc.robot.factories;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotState;
import frc.robot.commands.PathfindingAutoAlignCommand;
import frc.robot.subsystems.drive.DriveSubsystem;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/** Factories for reusable autonomous drive commands. */
public final class AutoFactory {
    private AutoFactory() {}

    /** Creates a pathfinding command to a robot- or game-specific target pose. */
    public static Command pathfindToPose(
            DriveSubsystem drive,
            RobotState robotState,
            Supplier<Pose2d> targetPose,
            DoubleSupplier throttle,
            DoubleSupplier strafe) {
        return new PathfindingAutoAlignCommand(drive, robotState, targetPose, throttle, strafe);
    }
}
