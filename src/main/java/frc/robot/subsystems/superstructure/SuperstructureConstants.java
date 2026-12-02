package frc.robot.subsystems.superstructure;

import frc.robot.util.LoggedTunableNumber;

public final class SuperstructureConstants {

    private SuperstructureConstants() {}

    /** Call this method at robot startup to ensure all tunable numbers are registered. */
    public static void init() {
        // Accessing a LoggedTunableNumber forces class initialization and NT registration
    }

    // ==================== Intake Roller Velocity ====================
    public static final double INTAKE_ROLLER_VELOCITY_RAD_PER_SEC = 500.0; // rad/s

    // ==================== Spindexer Velocities ====================
    public static final double SPINDEXER_VELOCITY_RAD_PER_SEC = 50.0; // rad/s
    public static final double FEEDER_VELOCITY_RAD_PER_SEC = 120.0; // rad/s
    public static final double LEFT_FEEDER_FLYWHEEL_VELOCITY = 400.0; // rad/s

    // ==================== Position Tolerances ====================
    public static final double ARM_POSITION_TOLERANCE_RAD = 0.5;

    // ==================== Shooting Debounce ====================
    public static final double FLYWHEEL_READY_DEBOUNCE_SEC = 0.1;

    // ==================== Shooting Agitation (Wiggle) ====================
    public static final LoggedTunableNumber WIGGLE_ENABLED =
            new LoggedTunableNumber("Superstructure/Agitation/WiggleEnabled", 1);
    public static final LoggedTunableNumber WIGGLE_FREQUENCY_HZ =
            new LoggedTunableNumber("Superstructure/Agitation/WiggleFrequencyHz", 0.5);
}
