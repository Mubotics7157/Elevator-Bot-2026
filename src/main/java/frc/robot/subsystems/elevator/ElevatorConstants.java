package frc.robot.subsystems.elevator;

import com.ctre.phoenix6.CANBus;
import edu.wpi.first.math.util.Units;
import frc.robot.util.LoggedTunableNumber;

/**
 * Constants for the Elevator subsystem. Stores CAN IDs, mechanical dimensions, soft limits, level
 * setpoints, current limits, and live-tunable PID / Motion Magic gains.
 */
public final class ElevatorConstants {

    private ElevatorConstants() {}

    // Unique ID so LoggedTunableNumber knows whether this class has already processed a change
    private static final int ELEVATOR_TUNABLE_ID = "ElevatorConstants".hashCode();

    // ==================== Motor CAN IDs ====================
    public static final int LEAD_MOTOR_ID = 30; // TODO: verify CAN ID against wiring.
    public static final int FOLLOWER_MOTOR_ID = 31; // TODO: verify CAN ID against wiring.
    public static final boolean FOLLOWER_OPPOSED =
            true; // TODO: set false if both motors spin the same direction.
    public static final CANBus CAN_BUS = new CANBus("rio"); // TODO: verify CAN bus name.

    // ==================== Physical Geometry ====================
    public static final double GEAR_RATIO =
            9.0; // TODO: motor rotations per 1 drum/sprocket rotation.
    public static final double DRUM_RADIUS_METERS =
            Units.inchesToMeters(1.0); // TODO: measure pitch radius of drive pulley/sprocket.
    // 1.0 for continuous rigging; 2.0 for 2-stage cascade rigging (carriage moves 2x drum travel).
    public static final double CARRIAGE_STAGE_MULTIPLIER =
            2.0; // TODO: match your elevator rigging.
    public static final double CARRIAGE_MASS_KG =
            6.0; // TODO: estimate carriage + arm mass for simulation.

    // Distance the carriage travels (meters) per 1 full rotation of the drive drum
    public static final double METERS_PER_DRUM_ROTATION =
            2.0 * Math.PI * DRUM_RADIUS_METERS * CARRIAGE_STAGE_MULTIPLIER;

    // Motor rotations per 1 meter of carriage travel (used as TalonFX SensorToMechanismRatio
    // so TalonFX position and velocity work directly in meters and meters/second).
    public static final double MOTOR_ROTATIONS_PER_METER = GEAR_RATIO / METERS_PER_DRUM_ROTATION;

    // ==================== Soft Limits & Tolerances (meters) ====================
    public static final double MIN_HEIGHT_METERS = 0.0; // TODO: calibrate encoder zero at bottom.
    public static final double MAX_HEIGHT_METERS = 1.60; // TODO: measure max safe travel.
    public static final double POSITION_TOLERANCE_METERS =
            0.02; // 2 cm; TODO: tune at-goal tolerance against repeatability.

    // ==================== Level Setpoints (meters) ====================
    public static final LoggedTunableNumber STOW_HEIGHT_METERS =
            new LoggedTunableNumber(
                    "Elevator/Heights/StowMeters", 0.0); // TODO: calibrate safe stow height.
    public static final LoggedTunableNumber L1_HEIGHT_METERS =
            new LoggedTunableNumber("Elevator/Heights/L1Meters", 0.30); // TODO: tune on robot.
    public static final LoggedTunableNumber L2_HEIGHT_METERS =
            new LoggedTunableNumber("Elevator/Heights/L2Meters", 0.65); // TODO: tune on robot.
    public static final LoggedTunableNumber L3_HEIGHT_METERS =
            new LoggedTunableNumber("Elevator/Heights/L3Meters", 1.05); // TODO: tune on robot.
    public static final LoggedTunableNumber L4_HEIGHT_METERS =
            new LoggedTunableNumber("Elevator/Heights/L4Meters", 1.55); // TODO: tune on robot.

    // ==================== Current Limits (Amps) ====================
    public static final double STATOR_CURRENT_LIMIT =
            60.0; // TODO: validate against motor and mechanism load.
    public static final double SUPPLY_CURRENT_LIMIT =
            40.0; // TODO: validate against battery draw and breaker limits.

    // ==================== PID & Feedforward Gains (Slot 0) ====================
    // Uses GravityTypeValue.Elevator_Static in ElevatorIOReal because gravity is constant.
    public static final LoggedTunableNumber KS =
            new LoggedTunableNumber(
                    "Elevator/kS", 0.0); // TODO: tune static friction feedforward (V).
    public static final LoggedTunableNumber KV =
            new LoggedTunableNumber(
                    "Elevator/kV", 0.0); // TODO: tune velocity feedforward (V / (m/s)).
    public static final LoggedTunableNumber KA =
            new LoggedTunableNumber(
                    "Elevator/kA", 0.0); // TODO: tune acceleration feedforward (V / (m/s^2)).
    public static final LoggedTunableNumber KG =
            new LoggedTunableNumber(
                    "Elevator/kG", 0.35); // TODO: tune gravity hold feedforward (V).
    public static final LoggedTunableNumber KP =
            new LoggedTunableNumber("Elevator/kP", 20.0); // TODO: tune proportional gain (V / m).
    public static final LoggedTunableNumber KI =
            new LoggedTunableNumber("Elevator/kI", 0.0); // TODO: tune integral gain if needed.
    public static final LoggedTunableNumber KD =
            new LoggedTunableNumber("Elevator/kD", 0.5); // TODO: tune derivative gain (V / (m/s)).

    // ==================== Motion Magic Parameters ====================
    public static final LoggedTunableNumber MOTION_MAGIC_CRUISE_VELOCITY =
            new LoggedTunableNumber(
                    "Elevator/MMCruiseVel", 1.5); // TODO: tune safe max speed (m/s).
    public static final LoggedTunableNumber MOTION_MAGIC_ACCELERATION =
            new LoggedTunableNumber(
                    "Elevator/MMAccel", 3.0); // TODO: tune safe acceleration (m/s^2).
    public static final LoggedTunableNumber MOTION_MAGIC_JERK =
            new LoggedTunableNumber(
                    "Elevator/MMJerk", 0.0); // TODO: tune jerk (m/s^3); 0 = trapezoidal.

    // ==================== Status Signal Update Frequency ====================
    public static final double STATUS_SIGNAL_UPDATE_FREQUENCY =
            50.0; // Hz; TODO: verify telemetry rate and CAN utilization.

    /** Checks if any PID, feedforward, or Motion Magic tunable value has changed. */
    public static boolean hasAnyPIDChanged() {
        return KS.hasChanged(ELEVATOR_TUNABLE_ID)
                || KV.hasChanged(ELEVATOR_TUNABLE_ID)
                || KA.hasChanged(ELEVATOR_TUNABLE_ID)
                || KG.hasChanged(ELEVATOR_TUNABLE_ID)
                || KP.hasChanged(ELEVATOR_TUNABLE_ID)
                || KI.hasChanged(ELEVATOR_TUNABLE_ID)
                || KD.hasChanged(ELEVATOR_TUNABLE_ID)
                || MOTION_MAGIC_CRUISE_VELOCITY.hasChanged(ELEVATOR_TUNABLE_ID)
                || MOTION_MAGIC_ACCELERATION.hasChanged(ELEVATOR_TUNABLE_ID)
                || MOTION_MAGIC_JERK.hasChanged(ELEVATOR_TUNABLE_ID);
    }
}
