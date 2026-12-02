package frc.robot.subsystems.shooter.hood;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.signals.InvertedValue;
import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.util.LoggedTunableNumber;

/**
 * Constants for the Hood subsystem. Contains motor IDs, gear ratios, current limits, and tunable
 * PID gains. Supports dual hood configuration via HoodSide enum with side-specific PID gains.
 */
public final class HoodConstants {

    private HoodConstants() {}

    // Hash codes for tunable change detection (one per side)
    private static final int LEFT_TUNABLE_ID = "HoodConstantsLeft".hashCode();
    private static final int RIGHT_TUNABLE_ID = "HoodConstantsRight".hashCode();

    // ==================== Hood Side Configuration ====================
    /** Enum defining left and right hood configurations with side-specific PID gains. */
    public enum HoodSide {
        LEFT(
                43, // CAN ID
                InvertedValue.Clockwise_Positive,
                new Translation2d(-0.15, 0.10), // Robot-relative mounting offset
                "Left",
                LEFT_TUNABLE_ID,
                new LoggedTunableNumber("Hood/Left/kS", 0.0),
                new LoggedTunableNumber("Hood/Left/kV", 0.0),
                new LoggedTunableNumber("Hood/Left/kA", 0.0),
                new LoggedTunableNumber("Hood/Left/kG", 1.138),
                new LoggedTunableNumber("Hood/Left/kP", 16.2),
                new LoggedTunableNumber("Hood/Left/kI", 0.0),
                new LoggedTunableNumber("Hood/Left/kD", 2.0),
                new LoggedTunableNumber("Hood/Left/GravityArmPositionOffsetRot", 0.0)),
        RIGHT(
                46, // CAN ID
                InvertedValue.CounterClockwise_Positive,
                new Translation2d(-0.15, -0.10), // Robot-relative mounting offset
                "Right",
                RIGHT_TUNABLE_ID,
                new LoggedTunableNumber("Hood/Right/kS", 0.0),
                new LoggedTunableNumber("Hood/Right/kV", 0.0),
                new LoggedTunableNumber("Hood/Right/kA", 0.0),
                new LoggedTunableNumber("Hood/Right/kG", 1.138),
                new LoggedTunableNumber("Hood/Right/kP", 16.2),
                new LoggedTunableNumber("Hood/Right/kI", 0.0),
                new LoggedTunableNumber("Hood/Right/kD", 2.0),
                new LoggedTunableNumber("Hood/Right/GravityArmPositionOffsetRot", 0.0));

        public final int motorCanId;
        public final InvertedValue motorInverted;
        public final Translation2d mountingOffset;
        public final String logPrefix;
        public final int tunableId;

        // Side-specific PID gains
        public final LoggedTunableNumber kS;
        public final LoggedTunableNumber kV;
        public final LoggedTunableNumber kA;
        public final LoggedTunableNumber kG;
        public final LoggedTunableNumber kP;
        public final LoggedTunableNumber kI;
        public final LoggedTunableNumber kD;
        public final LoggedTunableNumber gravityArmPositionOffsetRot;

        HoodSide(
                int motorCanId,
                InvertedValue motorInverted,
                Translation2d mountingOffset,
                String logPrefix,
                int tunableId,
                LoggedTunableNumber kS,
                LoggedTunableNumber kV,
                LoggedTunableNumber kA,
                LoggedTunableNumber kG,
                LoggedTunableNumber kP,
                LoggedTunableNumber kI,
                LoggedTunableNumber kD,
                LoggedTunableNumber gravityArmPositionOffsetRot) {
            this.motorCanId = motorCanId;
            this.motorInverted = motorInverted;
            this.mountingOffset = mountingOffset;
            this.logPrefix = logPrefix;
            this.tunableId = tunableId;
            this.kS = kS;
            this.kV = kV;
            this.kA = kA;
            this.kG = kG;
            this.kP = kP;
            this.kI = kI;
            this.kD = kD;
            this.gravityArmPositionOffsetRot = gravityArmPositionOffsetRot;
        }

        /**
         * Checks if any PID gains have changed for this side.
         *
         * @return True if any gains changed
         */
        public boolean hasAnyPIDChanged() {
            return kS.hasChanged(tunableId)
                    || kV.hasChanged(tunableId)
                    || kA.hasChanged(tunableId)
                    || kG.hasChanged(tunableId)
                    || kP.hasChanged(tunableId)
                    || kI.hasChanged(tunableId)
                    || kD.hasChanged(tunableId)
                    || gravityArmPositionOffsetRot.hasChanged(tunableId);
        }
    }

    // ==================== Physical Dimensions ====================
    /** Height of the hood pivot point above the floor in meters. */
    public static final double HOOD_HEIGHT_METERS = 0.55; // TODO: Update with actual height

    // ==================== CAN Bus ====================
    public static final CANBus CAN_BUS = new CANBus("swerve");

    // ==================== Gear Ratio ====================
    // Motor rotations to hood rotations
    public static final double GEAR_RATIO = 12.3333333;

    // ==================== Current Limits (Amps) ====================
    public static final double STATOR_CURRENT_LIMIT = 40.0;

    // ==================== Motion Magic Parameters ====================
    public static final LoggedTunableNumber MOTION_MAGIC_EXPO_kV =
            new LoggedTunableNumber("Hood/MMExpo_kV", 0.0); // 0.12 V/rps for Motion Magic Expo
    public static final LoggedTunableNumber MOTION_MAGIC_EXPO_kA =
            new LoggedTunableNumber("Hood/MMExpo_kA", 0.0); // 0.01 V/rps^2 for Motion Magic Expo
    public static final LoggedTunableNumber MOTION_MAGIC_CRUISE_VELOCITY =
            new LoggedTunableNumber(
                    "Hood/MMCruiseVel", 36.99999); // rot/s (motor-equivalent legacy)
    public static final LoggedTunableNumber MOTION_MAGIC_ACCELERATION =
            new LoggedTunableNumber("Hood/MMAccel", 200.0); // rot/s^2 (motor-equivalent legacy)
    public static final LoggedTunableNumber MOTION_MAGIC_JERK =
            new LoggedTunableNumber("Hood/MMJerk", 2000.0); // rot/s^3 (motor-equivalent legacy)

    // ==================== Position Constraints ====================
    public static final double MIN_ANGLE_RAD = Math.toRadians(15.0); // Minimum hood angle
    public static final double MAX_ANGLE_RAD = Math.toRadians(134.0); // Maximum hood angle

    /**
     * Hood angle to use when traversing under the trench. This angle ensures the robot fits under
     * the trench opening height (22.25 inches = ~56.5 cm). Set to minimum angle for maximum
     * clearance.
     */
    public static final double TRENCH_ANGLE_RAD = MIN_ANGLE_RAD;

    // ==================== Default Position (for encoder reset on startup) ====================
    /** Default hood position when robot starts - assumes hood is at minimum angle. */
    public static final double DEFAULT_POSITION_RAD = MIN_ANGLE_RAD;

    // ==================== Position Tolerance ====================
    public static final LoggedTunableNumber POSITION_TOLERANCE_RAD =
            new LoggedTunableNumber("Hood/ToleranceRad", Math.toRadians(10.0));

    // ==================== Status Signal Update Frequency ====================
    public static final double STATUS_SIGNAL_UPDATE_FREQUENCY = 50.0; // Hz

    // ==================== Simulation Constants ====================
    public static final double SIM_MOI = 0.005; // kg*m^2 moment of inertia
    public static final double SIM_LOOP_PERIOD = 0.02;

    // Hash code for Motion Magic tunable change detection
    private static final int MOTION_MAGIC_TUNABLE_ID = "HoodConstantsMotionMagic".hashCode();

    /**
     * Checks if any Motion Magic Expo parameters have changed.
     *
     * @return True if any parameters changed
     */
    public static boolean hasAnyMotionMagicChanged() {
        return MOTION_MAGIC_EXPO_kV.hasChanged(MOTION_MAGIC_TUNABLE_ID)
                || MOTION_MAGIC_EXPO_kA.hasChanged(MOTION_MAGIC_TUNABLE_ID)
                || MOTION_MAGIC_CRUISE_VELOCITY.hasChanged(MOTION_MAGIC_TUNABLE_ID)
                || MOTION_MAGIC_ACCELERATION.hasChanged(MOTION_MAGIC_TUNABLE_ID)
                || MOTION_MAGIC_JERK.hasChanged(MOTION_MAGIC_TUNABLE_ID);
    }
}
