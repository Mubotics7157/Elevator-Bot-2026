package frc.robot.subsystems.shooter;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.lib.util.FieldConstants;

/**
 * Utility class for shooter calculations. Contains static methods for distance calculations and
 * range checking.
 *
 * <p>This follows Team 254's pattern of using utility classes for reusable calculations.
 */
public final class ShooterUtil {

    private ShooterUtil() {}

    /**
     * Calculate 3D shooting distance from robot to target. This accounts for both horizontal
     * distance and height difference.
     *
     * @param robotPose Current robot pose on the field
     * @param targetTranslation Field-relative target position
     * @param turretHeight Height of turret pivot above ground (meters)
     * @param targetHeight Height of target opening above ground (meters)
     * @return 3D distance in meters
     */
    public static double calculateShootingDistance(
            Pose2d robotPose,
            Translation2d targetTranslation,
            double turretHeight,
            double targetHeight) {

        // 2D distance on field (horizontal)
        double dx = targetTranslation.getX() - robotPose.getX();
        double dy = targetTranslation.getY() - robotPose.getY();
        double distance2d = Math.hypot(dx, dy);

        // Height difference (vertical)
        double dz = targetHeight - turretHeight;

        // 3D pythagorean distance
        return Math.hypot(distance2d, dz);
    }

    /**
     * Get the height of the hub opening (target) from field constants.
     *
     * @return Hub height in meters
     */
    public static double getHubHeight() {
        return FieldConstants.Hub.height;
    }

    /**
     * Check if a given distance is within shootable range.
     *
     * @param distanceMeters Distance to check
     * @return True if within min/max shooting distance
     */
    public static boolean isWithinRange(double distanceMeters) {
        return ShooterSetpoints.isInRange(distanceMeters);
    }

    /**
     * Calculate field-relative angle from robot to target.
     *
     * @param robotPose Current robot pose
     * @param targetTranslation Target position on field
     * @return Angle in radians (field-relative)
     */
    public static double calculateAngleToTarget(Pose2d robotPose, Translation2d targetTranslation) {
        Translation2d robotToTarget = targetTranslation.minus(robotPose.getTranslation());
        return Math.atan2(robotToTarget.getY(), robotToTarget.getX());
    }

    /**
     * Calculate robot-relative angle from robot to target (accounts for robot heading).
     *
     * @param robotPose Current robot pose (includes rotation)
     * @param targetTranslation Target position on field
     * @return Angle in radians (robot-relative)
     */
    public static double calculateRobotRelativeAngleToTarget(
            Pose2d robotPose, Translation2d targetTranslation) {
        double fieldRelativeAngle = calculateAngleToTarget(robotPose, targetTranslation);
        double robotHeading = robotPose.getRotation().getRadians();
        return fieldRelativeAngle - robotHeading;
    }
}
