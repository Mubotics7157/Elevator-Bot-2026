package frc.robot.subsystems.superstructure;

public final class SuperstructureConstants {

    private SuperstructureConstants() {}

    /** Call this method at robot startup to ensure all tunable numbers are registered. */
    public static void init() {
        // Accessing a LoggedTunableNumber forces class initialization and NT registration
    }

    // ==================== Intake Roller Velocity ====================
    public static final double INTAKE_ROLLER_VELOCITY_RAD_PER_SEC =
            500.0; // rad/s; TODO: tune intake and scoring speed on the robot.

    // ==================== Position Tolerances ====================
    public static final double ARM_POSITION_TOLERANCE_RAD =
            0.5; // TODO: tune goal tolerance for reliable deployment and stow detection.
}
