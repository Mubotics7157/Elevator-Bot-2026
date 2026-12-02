package frc.robot.subsystems.shooter;

import frc.robot.lib.util.InterpolatingTreeMap;
import frc.robot.subsystems.shooter.hood.HoodConstants;
import frc.robot.util.LoggedTunableNumber;
import org.littletonrobotics.junction.Logger;

/**
 * Central location for shooter interpolating tree maps. Maps distance to flywheel velocity and hood
 * angle setpoints. Includes range checking for valid shooting distances.
 */
public final class ShooterSetpoints {

    private ShooterSetpoints() {}

    // ==================== Range Constants ====================
    /** Hub opening height in meters. */
    public static final double HUB_HEIGHT_METERS = 2.64;

    /** Minimum shootable distance in meters. */
    public static final double MIN_SHOOTING_DISTANCE = 1.70;

    /** Maximum shootable distance in meters. */
    public static final double MAX_SHOOTING_DISTANCE = 5.0;

    // ==================== Full Field Ferry Setpoints ====================
    /**
     * Flywheel RPM target while a full-field ferry is active. Tunable so the operator can dial this
     * in without rebuilding code.
     */
    public static final LoggedTunableNumber FULL_FIELD_FERRY_FLYWHEEL_RPM =
            new LoggedTunableNumber("Shooter/FullFieldFerry/FlywheelRPM", 3800.0);

    /**
     * Hood angle target while a full-field ferry is active. Defaults to the hood's mechanical max
     * angle so the ball clears the field; clamped against the soft limit by {@link
     * frc.robot.subsystems.shooter.hood.Hood#setAngle(double)}.
     */
    public static final LoggedTunableNumber FULL_FIELD_FERRY_HOOD_ANGLE_RAD =
            new LoggedTunableNumber(
                    "Shooter/FullFieldFerry/HoodAngleRad", HoodConstants.MAX_ANGLE_RAD);

    // ==================== Interpolation Maps ====================
    /** Distance (meters) to flywheel velocity (RPM) lookup table. */
    public static final InterpolatingTreeMap FLYWHEEL_VELOCITY_MAP = new InterpolatingTreeMap();

    /** Distance (meters) to hood angle (radians) lookup table. */
    public static final InterpolatingTreeMap HOOD_ANGLE_MAP = new InterpolatingTreeMap();

    /** Distance (meters) to launch time-of-flight (seconds) lookup table. */
    public static final InterpolatingTreeMap TIME_OF_FLIGHT_MAP = new InterpolatingTreeMap();

    static {
        // ==================== Flywheel Velocity Map ====================
        // Distance (m) -> Flywheel velocity (RPM)
        FLYWHEEL_VELOCITY_MAP
                .put(2.1, 1700)
                .put(2.739, 1900)
                .put(3.2, 1900)
                .put(4.135, 1900.0)
                .put(5, 2400);

        // ==================== Hood Angle Map ====================
        // Distance (m) -> Hood angle (radians)
        // Lower angles for closer shots, higher angles for farther shots
        HOOD_ANGLE_MAP
                .put(2.1, Math.toRadians(45))
                .put(2.739, Math.toRadians(58.5))
                .put(3.2, Math.toRadians(75))
                .put(4.135, Math.toRadians(134));

        // ==================== Time-Of-Flight Map ====================
        TIME_OF_FLIGHT_MAP.put(2.1, 1.2).put(2.739, 1.5).put(3.2, 1.42).put(4.135, 1.25);
    }

    // ==================== Range Checking ====================

    /**
     * Check if a given distance is within shootable range.
     *
     * @param distanceMeters Distance to check
     * @return True if within min/max shooting distance
     */
    public static boolean isInRange(double distanceMeters) {
        return distanceMeters >= MIN_SHOOTING_DISTANCE && distanceMeters <= MAX_SHOOTING_DISTANCE;
    }

    /**
     * Interpolates launcher time-of-flight at the given distance.
     *
     * @param distanceMeters Current shot distance
     * @return Estimated time-of-flight in seconds
     */
    public static double getTimeOfFlightSeconds(double distanceMeters) {
        return TIME_OF_FLIGHT_MAP.get(distanceMeters);
    }

    // ==================== Operator Offsets ====================

    private static double flywheelOffsetRPM = 0.0;
    private static double hoodOffsetRad = 0.0;

    /**
     * Adjusts the flywheel offset by the given delta.
     *
     * @param deltaRPM RPM to add to the current offset (negative to decrease)
     */
    public static void adjustFlywheelOffset(double deltaRPM) {
        flywheelOffsetRPM += deltaRPM;
        logOffsets();
    }

    /**
     * Adjusts the hood offset by the given delta in degrees.
     *
     * @param deltaDeg Degrees to add to the current offset (negative to decrease)
     */
    public static void adjustHoodOffset(double deltaDeg) {
        hoodOffsetRad += Math.toRadians(deltaDeg);
        logOffsets();
    }

    /** Gets the current flywheel offset in RPM. */
    public static double getFlywheelOffsetRPM() {
        return flywheelOffsetRPM;
    }

    /** Gets the current hood offset in radians. */
    public static double getHoodOffsetRad() {
        return hoodOffsetRad;
    }

    /** Resets both offsets to zero. */
    public static void resetOffsets() {
        flywheelOffsetRPM = 0.0;
        hoodOffsetRad = 0.0;
        logOffsets();
    }

    private static void logOffsets() {
        Logger.recordOutput("Shooter/Offsets/FlywheelRPM", flywheelOffsetRPM);
        Logger.recordOutput("Shooter/Offsets/HoodDeg", Math.toDegrees(hoodOffsetRad));
        Logger.recordOutput("Shooter/Offsets/HoodRad", hoodOffsetRad);
    }
}
