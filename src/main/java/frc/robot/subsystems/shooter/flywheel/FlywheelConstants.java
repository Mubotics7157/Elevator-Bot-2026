package frc.robot.subsystems.shooter.flywheel;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.signals.InvertedValue;
import frc.robot.util.LoggedTunableNumber;

/**
 * Constants for the Flywheel subsystem. Contains motor IDs, gear ratios, current limits, and
 * tunable PID gains. Supports dual flywheel configuration via FlywheelSide enum with side-specific
 * PID gains.
 */
public final class FlywheelConstants {

    private FlywheelConstants() {}

    // Hash codes for tunable change detection (one per side)
    private static final int LEFT_TUNABLE_ID = "FlywheelConstantsLeft".hashCode();
    private static final int RIGHT_TUNABLE_ID = "FlywheelConstantsRight".hashCode();

    // ==================== Flywheel Side Configuration ====================
    /** Enum defining left and right flywheel configurations with side-specific PID gains. */
    public enum FlywheelSide {
        LEFT(
                42, // CAN ID
                48, // LEFT CAN ID
                InvertedValue.CounterClockwise_Positive,
                "Left",
                LEFT_TUNABLE_ID,
                new LoggedTunableNumber("Flywheel/Left/kS", 15.71),
                new LoggedTunableNumber("Flywheel/Left/kV", 0.35),
                new LoggedTunableNumber("Flywheel/Left/kP", 21.4),
                new LoggedTunableNumber("Flywheel/Left/kI", 0.0),
                new LoggedTunableNumber("Flywheel/Left/kD", 0.0)),
        RIGHT(
                45, // CAN ID
                47, // LEFT CAN ID
                InvertedValue.CounterClockwise_Positive,
                "Right",
                RIGHT_TUNABLE_ID,
                new LoggedTunableNumber("Flywheel/Right/kS", 15.71),
                new LoggedTunableNumber("Flywheel/Right/kV", 0.35),
                new LoggedTunableNumber("Flywheel/Right/kP", 21.4),
                new LoggedTunableNumber("Flywheel/Right/kI", 0.0),
                new LoggedTunableNumber("Flywheel/Right/kD", 0.0));

        public final int motorCanId;
        public final int leftMotorCanId;
        public final InvertedValue motorInverted;
        public final String logPrefix;
        public final int tunableId;

        // Side-specific PID gains
        public final LoggedTunableNumber kS;
        public final LoggedTunableNumber kV;
        public final LoggedTunableNumber kP;
        public final LoggedTunableNumber kI;
        public final LoggedTunableNumber kD;

        FlywheelSide(
                int motorCanId,
                int leftMotorCanId,
                InvertedValue motorInverted,
                String logPrefix,
                int tunableId,
                LoggedTunableNumber kS,
                LoggedTunableNumber kV,
                LoggedTunableNumber kP,
                LoggedTunableNumber kI,
                LoggedTunableNumber kD) {
            this.motorCanId = motorCanId;
            this.leftMotorCanId = leftMotorCanId;
            this.motorInverted = motorInverted;
            this.logPrefix = logPrefix;
            this.tunableId = tunableId;
            this.kS = kS;
            this.kV = kV;
            this.kP = kP;
            this.kI = kI;
            this.kD = kD;
        }

        /**
         * Checks if any PID gains have changed for this side.
         *
         * @return True if any gains changed
         */
        public boolean hasAnyPIDChanged() {
            return kS.hasChanged(tunableId)
                    || kV.hasChanged(tunableId)
                    || kP.hasChanged(tunableId)
                    || kI.hasChanged(tunableId)
                    || kD.hasChanged(tunableId);
        }
    }

    // ==================== CAN Bus ====================
    public static final CANBus CAN_BUS = new CANBus("swerve");

    // ==================== Gear Ratio ====================
    // Motor rotations to flywheel rotations
    public static final double GEAR_RATIO = 1.4;

    // ==================== Current Limits (Amps) ====================
    public static final double STATOR_CURRENT_LIMIT = 80.0;

    // ==================== Torque Current Limits ====================
    public static final LoggedTunableNumber TORQUE_CURRENT_PEAK_AMPS =
            new LoggedTunableNumber("Flywheel/TorqueCurrentPeakAmps", 130.0);

    // ==================== Velocity Tolerance ====================
    public static final LoggedTunableNumber VELOCITY_TOLERANCE_RPM =
            new LoggedTunableNumber("Flywheel/ToleranceRPM", 1000.0);

    // ==================== Status Signal Update Frequency ====================s
    public static final double STATUS_SIGNAL_UPDATE_FREQUENCY = 50.0; // Hz

    // ==================== Bang-Bang Control ====================
    // Extremely high gain used to emulate bang-bang behavior in Talon velocity mode.
    public static final LoggedTunableNumber BANG_BANG_KP =
            new LoggedTunableNumber("Flywheel/BangBangkP", 999999.0);

    // ==================== Phase Control Tunables ====================
    // RPM threshold for transitioning from STARTUP to IDLE phase
    public static final LoggedTunableNumber STARTUP_READY_RPM =
            new LoggedTunableNumber("Flywheel/StartupReadyRPM", 80.0);

    // RPM threshold for transitioning from RECOVERY to IDLE phase
    public static final LoggedTunableNumber RECOVERY_READY_RPM =
            new LoggedTunableNumber("Flywheel/RecoveryReadyRPM", 60.0);

    // Velocity drop threshold to detect ball entry
    public static final LoggedTunableNumber BALL_ENTRY_DROP_RPM =
            new LoggedTunableNumber("Flywheel/BallEntryDropRPM", 120.0);

    // Duration to apply constant torque during ball phase
    public static final LoggedTunableNumber BALL_PHASE_DURATION_SEC =
            new LoggedTunableNumber("Flywheel/BallPhaseDurationSec", 0.06);

    // Torque current to apply during ball phase
    public static final LoggedTunableNumber BALL_TORQUE_CURRENT_AMPS =
            new LoggedTunableNumber("Flywheel/BallTorqueCurrentAmps", 29.0);

    // ==================== Simulation Constants ====================
    public static final double SIM_MOI = 0.01; // kg*m^2 moment of inertia
}
