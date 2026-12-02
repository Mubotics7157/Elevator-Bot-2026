package frc.robot.dashboard;

/**
 * Constants for tunable value defaults.
 *
 * <p>Only includes constants for currently active subsystems. Add tuning constants for other
 * subsystems when they are enabled in RobotContainer.
 */
public final class DashboardConstants {

    private DashboardConstants() {}

    // ==================== Drive Tunable Defaults ====================
    public static final class DriveTuning {
        public static final double DEFAULT_HEADING_KP = 5.0;
        public static final double DEFAULT_HEADING_KD = 0.0;
    }
}
