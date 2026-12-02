package frc.robot.subsystems.spindexer;

import com.ctre.phoenix6.CANBus;
import frc.robot.util.LoggedTunableNumber;

/**
 * Constants for the Spindexer subsystem. Contains motor IDs, gear ratios, current limits, and
 * tunable PID gains. Supports separate PID profiles for spindexer, left feeder, and right feeder.
 */
public final class SpindexerConstants {

    private SpindexerConstants() {}

    // Hash codes for tunable change detection
    private static final int SPINDEXER_TUNABLE_ID = "SpindexerConstantsSpindexer".hashCode();
    private static final int LEFT_FEEDER_TUNABLE_ID = "SpindexerConstantsLeftFeeder".hashCode();
    private static final int RIGHT_FEEDER_TUNABLE_ID = "SpindexerConstantsRightFeeder".hashCode();

    // ==================== Motor CAN IDs ====================
    public static final int SPINDEXER_MOTOR_ID = 32;
    public static final int LEFT_FEEDER_MOTOR_ID = 31;
    public static final int RIGHT_FEEDER_MOTOR_ID = 33;
    public static final CANBus CAN_BUS = new CANBus("swerve");

    // ==================== Gear Ratios ====================
    public static final double SPINDEXER_GEAR_RATIO = 9.58333333;
    public static final double FEEDER_GEAR_RATIO = 4.5;

    // ==================== Current Limits (Amps) ====================
    public static final double SPINDEXER_STATOR_CURRENT_LIMIT = 40.0;
    public static final double FEEDER_STATOR_CURRENT_LIMIT = 40.0;

    // ==================== Duty Cycle Constants ====================
    public static final double SPINDEXER_DUTY_CYCLE = 0.6;
    public static final double FEEDER_DUTY_CYCLE = 0.8;

    // ==================== Spindexer Velocity PID Gains (Slot 0) ====================
    public static final LoggedTunableNumber SPINDEXER_KS =
            new LoggedTunableNumber("Spindexer/Spindexer/kS", 4.0);
    public static final LoggedTunableNumber SPINDEXER_KV =
            new LoggedTunableNumber("Spindexer/Spindexer/kV", 0.12);
    public static final LoggedTunableNumber SPINDEXER_KA =
            new LoggedTunableNumber("Spindexer/Spindexer/kA", 0.0);
    public static final LoggedTunableNumber SPINDEXER_KP =
            new LoggedTunableNumber("Spindexer/Spindexer/kP", 10.0);
    public static final LoggedTunableNumber SPINDEXER_KI =
            new LoggedTunableNumber("Spindexer/Spindexer/kI", 0.0);
    public static final LoggedTunableNumber SPINDEXER_KD =
            new LoggedTunableNumber("Spindexer/Spindexer/kD", 0.0);

    // ==================== Left Feeder Velocity PID Gains (Slot 0) ====================
    public static final LoggedTunableNumber LEFT_FEEDER_KS =
            new LoggedTunableNumber("Spindexer/LeftFeeder/kS", 9.0);
    public static final LoggedTunableNumber LEFT_FEEDER_KV =
            new LoggedTunableNumber("Spindexer/LeftFeeder/kV", 0.12);
    public static final LoggedTunableNumber LEFT_FEEDER_KA =
            new LoggedTunableNumber("Spindexer/LeftFeeder/kA", 0.0);
    public static final LoggedTunableNumber LEFT_FEEDER_KP =
            new LoggedTunableNumber("Spindexer/LeftFeeder/kP", 10.0);
    public static final LoggedTunableNumber LEFT_FEEDER_KI =
            new LoggedTunableNumber("Spindexer/LeftFeeder/kI", 0.0);
    public static final LoggedTunableNumber LEFT_FEEDER_KD =
            new LoggedTunableNumber("Spindexer/LeftFeeder/kD", 0.0);

    // ==================== Right Feeder Velocity PID Gains (Slot 0) ====================
    public static final LoggedTunableNumber RIGHT_FEEDER_KS =
            new LoggedTunableNumber("Spindexer/RightFeeder/kS", 9.0);
    public static final LoggedTunableNumber RIGHT_FEEDER_KV =
            new LoggedTunableNumber("Spindexer/RightFeeder/kV", 0.12);
    public static final LoggedTunableNumber RIGHT_FEEDER_KA =
            new LoggedTunableNumber("Spindexer/RightFeeder/kA", 0.0);
    public static final LoggedTunableNumber RIGHT_FEEDER_KP =
            new LoggedTunableNumber("Spindexer/RightFeeder/kP", 10.0);
    public static final LoggedTunableNumber RIGHT_FEEDER_KI =
            new LoggedTunableNumber("Spindexer/RightFeeder/kI", 0.0);
    public static final LoggedTunableNumber RIGHT_FEEDER_KD =
            new LoggedTunableNumber("Spindexer/RightFeeder/kD", 0.0);

    // ==================== Status Signal Update Frequency ====================
    public static final double STATUS_SIGNAL_UPDATE_FREQUENCY = 50.0; // Hz

    // ==================== Simulation Constants ====================
    public static final double SPINDEXER_MOI = 0.002;
    public static final double FEEDER_MOI = 0.001;

    /**
     * Checks if any spindexer PID gains have changed.
     *
     * @return True if any spindexer gains changed
     */
    public static boolean hasAnySpindexerPIDChanged() {
        return SPINDEXER_KS.hasChanged(SPINDEXER_TUNABLE_ID)
                || SPINDEXER_KV.hasChanged(SPINDEXER_TUNABLE_ID)
                || SPINDEXER_KA.hasChanged(SPINDEXER_TUNABLE_ID)
                || SPINDEXER_KP.hasChanged(SPINDEXER_TUNABLE_ID)
                || SPINDEXER_KI.hasChanged(SPINDEXER_TUNABLE_ID)
                || SPINDEXER_KD.hasChanged(SPINDEXER_TUNABLE_ID);
    }

    /**
     * Checks if any left feeder PID gains have changed.
     *
     * @return True if any left feeder gains changed
     */
    public static boolean hasAnyLeftFeederPIDChanged() {
        return LEFT_FEEDER_KS.hasChanged(LEFT_FEEDER_TUNABLE_ID)
                || LEFT_FEEDER_KV.hasChanged(LEFT_FEEDER_TUNABLE_ID)
                || LEFT_FEEDER_KA.hasChanged(LEFT_FEEDER_TUNABLE_ID)
                || LEFT_FEEDER_KP.hasChanged(LEFT_FEEDER_TUNABLE_ID)
                || LEFT_FEEDER_KI.hasChanged(LEFT_FEEDER_TUNABLE_ID)
                || LEFT_FEEDER_KD.hasChanged(LEFT_FEEDER_TUNABLE_ID);
    }

    /**
     * Checks if any right feeder PID gains have changed.
     *
     * @return True if any right feeder gains changed
     */
    public static boolean hasAnyRightFeederPIDChanged() {
        return RIGHT_FEEDER_KS.hasChanged(RIGHT_FEEDER_TUNABLE_ID)
                || RIGHT_FEEDER_KV.hasChanged(RIGHT_FEEDER_TUNABLE_ID)
                || RIGHT_FEEDER_KA.hasChanged(RIGHT_FEEDER_TUNABLE_ID)
                || RIGHT_FEEDER_KP.hasChanged(RIGHT_FEEDER_TUNABLE_ID)
                || RIGHT_FEEDER_KI.hasChanged(RIGHT_FEEDER_TUNABLE_ID)
                || RIGHT_FEEDER_KD.hasChanged(RIGHT_FEEDER_TUNABLE_ID);
    }
}
