package frc.robot.subsystems.shooter.turret;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.signals.InvertedValue;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.util.LoggedTunableNumber;

/**
 * Constants for the Turret subsystem. Contains motor IDs, gear ratios, current limits, PID gains,
 * motion magic parameters, and position constants.
 *
 * <p>Combines Mechanical Advantage's architectural patterns with Team 254's control parameters.
 * Supports multiple turrets via the TurretSide enum with side-specific PID gains.
 */
public final class TurretConstants {

    private TurretConstants() {}

    // Hash codes for tunable change detection (one per side)
    private static final int LEFT_TUNABLE_ID = "TurretConstantsLeft".hashCode();
    private static final int RIGHT_TUNABLE_ID = "TurretConstantsRight".hashCode();

    // ==================== Turret Side Configuration ====================
    /** Enum defining left and right turret configurations with side-specific PID gains. */
    public enum TurretSide {
        LEFT(
                41, // CAN ID
                InvertedValue.Clockwise_Positive,
                new Translation2d(-0.12, 0.2019), // Robot-relative mounting offset (+Y = left)
                "Left",
                Math.toRadians(0), // Roll offset for 3D visualization
                Math.toRadians(90), // Aim zero offset
                LEFT_TUNABLE_ID,
                new LoggedTunableNumber("Turret/Left/kS", 0.18),
                new LoggedTunableNumber("Turret/Left/kP", 70.0),
                new LoggedTunableNumber("Turret/Left/kI", 0.0),
                new LoggedTunableNumber("Turret/Left/kD", 6.9),
                new LoggedTunableNumber("Turret/Left/kV", 0.0),
                new LoggedTunableNumber("Turret/Left/kA", 0.0)),
        RIGHT(
                44, // CAN ID
                InvertedValue.Clockwise_Positive,
                new Translation2d(-0.12, -0.2019), // Robot-relative mounting offset (-Y = right)
                "Right",
                Math.toRadians(180), // Roll offset for 3D visualization
                Math.toRadians(-90), // Aim zero offset
                RIGHT_TUNABLE_ID,
                new LoggedTunableNumber("Turret/Right/kS", 0.18),
                new LoggedTunableNumber("Turret/Right/kP", 70),
                new LoggedTunableNumber("Turret/Right/kI", 0.0),
                new LoggedTunableNumber("Turret/Right/kD", 5),
                new LoggedTunableNumber("Turret/Right/kV", 0.0),
                new LoggedTunableNumber("Turret/Right/kA", 0.0));

        public final int motorCanId;
        public final InvertedValue motorInverted;
        public final Translation2d mountingOffset;
        public final String logPrefix;
        public final double rollOffset;
        public final double aimZeroOffsetRad;
        public final int tunableId;

        // Side-specific PID gains
        public final LoggedTunableNumber kS;
        public final LoggedTunableNumber kP;
        public final LoggedTunableNumber kI;
        public final LoggedTunableNumber kD;
        public final LoggedTunableNumber kV;
        public final LoggedTunableNumber kA;

        TurretSide(
                int motorCanId,
                InvertedValue motorInverted,
                Translation2d mountingOffset,
                String logPrefix,
                double rollOffset,
                double aimZeroOffsetRad,
                int tunableId,
                LoggedTunableNumber kS,
                LoggedTunableNumber kP,
                LoggedTunableNumber kI,
                LoggedTunableNumber kD,
                LoggedTunableNumber kV,
                LoggedTunableNumber kA) {
            this.motorCanId = motorCanId;
            this.motorInverted = motorInverted;
            this.mountingOffset = mountingOffset;
            this.logPrefix = logPrefix;
            this.rollOffset = rollOffset;
            this.aimZeroOffsetRad = aimZeroOffsetRad;
            this.tunableId = tunableId;
            this.kS = kS;
            this.kP = kP;
            this.kI = kI;
            this.kD = kD;
            this.kV = kV;
            this.kA = kA;
        }

        /**
         * Checks if any PID gains have changed for this side.
         *
         * @return True if any gains changed
         */
        public boolean hasAnyPIDChanged() {
            return kS.hasChanged(tunableId)
                    || kP.hasChanged(tunableId)
                    || kI.hasChanged(tunableId)
                    || kD.hasChanged(tunableId)
                    || kV.hasChanged(tunableId)
                    || kA.hasChanged(tunableId);
        }
    }

    // ==================== CAN Bus ====================
    public static final CANBus CAN_BUS = new CANBus("swerve");

    // ==================== Gear Ratio ====================
    // Motor rotations per turret rotation.
    public static final double TURRET_GEAR_RATIO = 19.7222222;

    // ==================== Current Limits (Amps) ====================
    // Team 254 uses 150A stator limit for turret
    public static final double STATOR_CURRENT_LIMIT = 150.0;

    // ==================== Motion Magic Expo Parameters (Tunable)
    // ====================
    // Required for MotionMagicExpoTorqueCurrentFOC - uses exponential profile
    // Note: Expo_kV and Expo_kA are always in Volts, regardless of control output
    // type
    public static final LoggedTunableNumber MOTION_MAGIC_EXPO_kV =
            new LoggedTunableNumber(
                    "Turret/MMExpo_kV", 0.12); // V/rps - voltage to maintain velocity
    public static final LoggedTunableNumber MOTION_MAGIC_EXPO_kA =
            new LoggedTunableNumber("Turret/MMExpo_kA", 0.07); // V/(rps/s) - voltage to apply accel
    // Cruise velocity is optional - 0 allows max velocity based on Expo_kV
    public static final LoggedTunableNumber MOTION_MAGIC_CRUISE_VELOCITY =
            new LoggedTunableNumber("Turret/MMCruiseVel", 90.0); // rot/s (motor) 90
    public static final LoggedTunableNumber MOTION_MAGIC_ACCELERATION =
            new LoggedTunableNumber("Turret/MMAccel", 900.0); // rot/s^2 (motor) 900
    public static final LoggedTunableNumber MOTION_MAGIC_JERK =
            new LoggedTunableNumber("Turret/MMJerk", 10000.0); // rot/s^3 10000
    // (motor)

    // ==================== Rear No-Go Window / Soft Limits ====================
    // Turret is near-360 with a small mechanical interference zone at the back.
    public static final double REAR_NO_GO_WIDTH_DEG = 4.0;
    public static final double SOFT_LIMIT_FORWARD_RAD = Math.toRadians(270);
    public static final double SOFT_LIMIT_REVERSE_RAD = Math.toRadians(-90);

    public static final double LEFT_SOFT_LIMIT_FORWARD_RAD = Math.toRadians(90);
    public static final double LEFT_SOFT_LIMIT_REVERSE_RAD = Math.toRadians(-270);

    /**
     * Gets the forward soft limit for the specified turret side.
     *
     * @param side The turret side
     * @return Forward soft limit in mechanism radians
     */
    public static double getForwardSoftLimitRad(TurretSide side) {
        return side == TurretSide.LEFT ? LEFT_SOFT_LIMIT_FORWARD_RAD : SOFT_LIMIT_FORWARD_RAD;
    }

    /**
     * Gets the reverse soft limit for the specified turret side.
     *
     * @param side The turret side
     * @return Reverse soft limit in mechanism radians
     */
    public static double getReverseSoftLimitRad(TurretSide side) {
        return side == TurretSide.LEFT ? LEFT_SOFT_LIMIT_REVERSE_RAD : SOFT_LIMIT_REVERSE_RAD;
    }

    /**
     * Clamps a turret position to the valid mechanism range for the specified side.
     *
     * @param side The turret side
     * @param positionRad The requested mechanism position in radians
     * @return Position limited to the side-specific soft-limit range
     */
    public static double clampToSoftLimits(TurretSide side, double positionRad) {
        return MathUtil.clamp(
                positionRad, getReverseSoftLimitRad(side), getForwardSoftLimitRad(side));
    }

    // ==================== Launch-On-The-Move ====================
    // Predictive phase-delay compensation before solving targeting.
    public static final LoggedTunableNumber PRELAUNCH_LOOKAHEAD_SEC =
            new LoggedTunableNumber("Turret/PrelaunchLookaheadSec", 0.08);

    // Iterations for TOF/position convergence.
    public static final int LAUNCH_LOOKAHEAD_ITERATIONS = 3;

    // ==================== Position Tolerance (Tunable) ====================
    // Single tolerance used for all turret at-target checks including shooting readiness.
    public static final LoggedTunableNumber POSITION_TOLERANCE_RAD =
            new LoggedTunableNumber("Turret/PositionToleranceRad", Math.toRadians(5.0));
    public static final LoggedTunableNumber POSITION_DEADZONE_ENTER_RAD =
            new LoggedTunableNumber("Turret/PositionDeadzoneEnterRad", Math.toRadians(0.75));
    public static final LoggedTunableNumber POSITION_DEADZONE_EXIT_RAD =
            new LoggedTunableNumber("Turret/PositionDeadzoneExitRad", Math.toRadians(1.25));

    // ==================== Motor Disconnect Detection ====================
    // Mechanical Advantage style: debounce motor connection status
    public static final double DISCONNECT_DEBOUNCE_TIME_SEC = 0.5;

    // ==================== Status Signal Update Frequency ====================
    public static final double STATUS_SIGNAL_UPDATE_FREQUENCY = 50.0; // Hz

    // ==================== Wrap-Around Constants (Team 254 style)
    // ====================
    /**
     * Time to wait before applying wrap optimization to prevent oscillation during mode changes.
     */
    public static final double UNWRAP_DELAY_SECONDS = 0.5;

    /** Position threshold for considering turret "unwrapped" and ready for path optimization. */
    public static final double UNWRAP_POSITION_THRESHOLD_RAD = Math.toRadians(10.0);

    /**
     * Band around +/-180 deg where robot-relative target sign is latched to prevent seam flopping
     * from lookahead/velocity jitter.
     */
    public static final double REAR_SEAM_LATCH_BAND_RAD = Math.toRadians(20.0);

    // ==================== Simulation Constants ====================
    public static final double SIM_MOI = 0.1; // kg*m^2 moment of inertia
    public static final double SIM_LOOP_PERIOD = 0.02; // 20ms simulation update period

    // ==================== Physical Dimensions ====================
    /** Height of the turret pivot point above the floor in meters. */
    public static final double TURRET_HEIGHT_METERS = 0.387;

    // Hash code for Motion Magic tunable change detection
    private static final int MOTION_MAGIC_TUNABLE_ID = "TurretConstantsMotionMagic".hashCode();

    /**
     * Checks if any Motion Magic Expo parameters have changed.
     *
     * @return True if any parameters changed
     */
    public static boolean hasAnyMotionMagicChanged() {
        return MOTION_MAGIC_CRUISE_VELOCITY.hasChanged(MOTION_MAGIC_TUNABLE_ID)
                || MOTION_MAGIC_ACCELERATION.hasChanged(MOTION_MAGIC_TUNABLE_ID)
                || MOTION_MAGIC_JERK.hasChanged(MOTION_MAGIC_TUNABLE_ID);
    }
}
