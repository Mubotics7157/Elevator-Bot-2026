package frc.robot.subsystems.intake;

import com.ctre.phoenix6.CANBus;
import frc.robot.util.LoggedTunableNumber;

/**
 * Constants for the Intake subsystem. Contains motor IDs, gear ratios, current limits, PID gains,
 * and position constants. Supports separate tunable PID profiles for roller velocity and arm
 * position control.
 */
public final class IntakeConstants {

    private IntakeConstants() {}

    // Hash codes for tunable change detection
    private static final int ROLLER_TUNABLE_ID = "IntakeConstantsRoller".hashCode();
    private static final int ARM_TUNABLE_ID = "IntakeConstantsArm".hashCode();

    // ==================== Motor CAN IDs ====================
    public static final int ROLLER_MOTOR_ID = 24; // TODO: verify CAN ID against wiring.
    public static final int ROLLER_MOTOR_ID_LEFT = 23; // TODO: verify CAN ID against wiring.
    public static final int INTAKE_ARM_ID = 22; // TODO: verify CAN ID against wiring.
    public static final int INTAKE_ARM_ID_LEFT = 21; // TODO: verify CAN ID against wiring.
    public static final CANBus CAN_BUS = new CANBus("rio"); // TODO: verify the configured CAN bus.
    // ==================== Gear Ratios ====================
    public static final double ROLLER_GEAR_RATIO =
            1.42857143; // TODO: verify from the built gearbox.
    public static final double ARM_GEAR_RATIO = 47.1428571; // TODO: verify from the built gearbox.

    // ==================== Arm Position Constants (radians) ====================
    public static final double ARM_STOWED_POSITION =
            0.0; // TODO: calibrate against the physical stow stop and establish startup zeroing.
    public static final double ARM_DEPLOYED_POSITION =
            -2.2; // TODO: calibrate safe deployed angle on the robot.

    // Deadzone tolerance: when the arm is within this distance of the setpoint,
    // stop the motor to prevent it from continuously pushing against hard stops.
    public static final double ARM_DEADZONE_TOLERANCE_RAD =
            0.15; // ~8.6 degrees; TODO: tune to avoid stop impacts and chatter.

    // ==================== Current Limits (Amps) ====================
    public static final double ROLLER_STATOR_CURRENT_LIMIT =
            40.0; // TODO: validate against motor and mechanism loads.
    public static final double ARM_STATOR_CURRENT_LIMIT =
            40.0; // TODO: validate against motor and mechanism loads.

    // ==================== Roller Velocity PID Gains (Slot 0) ====================
    public static final LoggedTunableNumber ROLLER_KS =
            new LoggedTunableNumber(
                    "Intake/Roller/kS", 0.0); // TODO: tune roller static feedforward.
    public static final LoggedTunableNumber ROLLER_KV =
            new LoggedTunableNumber(
                    "Intake/Roller/kV", 0.12); // TODO: tune roller velocity feedforward.
    public static final LoggedTunableNumber ROLLER_KA =
            new LoggedTunableNumber(
                    "Intake/Roller/kA", 0.0); // TODO: tune roller acceleration feedforward.
    public static final LoggedTunableNumber ROLLER_KP =
            new LoggedTunableNumber(
                    "Intake/Roller/kP", 5.0); // TODO: tune roller velocity proportional gain.
    public static final LoggedTunableNumber ROLLER_KI =
            new LoggedTunableNumber(
                    "Intake/Roller/kI", 0.0); // TODO: tune roller velocity integral gain if needed.
    public static final LoggedTunableNumber ROLLER_KD =
            new LoggedTunableNumber(
                    "Intake/Roller/kD",
                    0.0); // TODO: tune roller velocity derivative gain if needed.

    // ==================== Arm Position PID Gains (Slot 0) ====================
    public static final LoggedTunableNumber ARM_KS =
            new LoggedTunableNumber("Intake/Arm/kS", 0.0); // TODO: tune arm static feedforward.
    public static final LoggedTunableNumber ARM_KV =
            new LoggedTunableNumber("Intake/Arm/kV", 0.0); // TODO: tune arm velocity feedforward.
    public static final LoggedTunableNumber ARM_KA =
            new LoggedTunableNumber(
                    "Intake/Arm/kA", 0.0); // TODO: tune arm acceleration feedforward.
    public static final LoggedTunableNumber ARM_KG =
            new LoggedTunableNumber("Intake/Arm/kG", 0.212); // TODO: tune arm gravity compensation.
    public static final LoggedTunableNumber ARM_KP =
            new LoggedTunableNumber(
                    "Intake/Arm/kP", 53.0); // TODO: tune arm position proportional gain.
    public static final LoggedTunableNumber ARM_KI =
            new LoggedTunableNumber(
                    "Intake/Arm/kI", 0.0); // TODO: tune arm position integral gain if needed.
    public static final LoggedTunableNumber ARM_KD =
            new LoggedTunableNumber(
                    "Intake/Arm/kD", 4.25); // TODO: tune arm position derivative gain.
    public static final LoggedTunableNumber ARM_GRAVITY_OFFSET_ROT =
            new LoggedTunableNumber(
                    "Intake/Arm/GravityOffsetRot",
                    0.0); // TODO: calibrate arm gravity angle offset.

    // ==================== Arm Motion Magic Parameters ====================
    public static final LoggedTunableNumber ARM_MOTION_MAGIC_EXPO_KV =
            new LoggedTunableNumber(
                    "Intake/Arm/MMExpo_kV",
                    0.12); // TODO: tune Motion Magic Expo velocity constant.
    public static final LoggedTunableNumber ARM_MOTION_MAGIC_EXPO_KA =
            new LoggedTunableNumber(
                    "Intake/Arm/MMExpo_kA",
                    0.1); // TODO: tune Motion Magic Expo acceleration constant.
    public static final LoggedTunableNumber ARM_MOTION_MAGIC_CRUISE_VELOCITY =
            new LoggedTunableNumber(
                    "Intake/Arm/MMCruiseVel",
                    25.0); // TODO: tune safe arm cruise velocity (mechanism rotations/s).
    public static final LoggedTunableNumber ARM_MOTION_MAGIC_ACCELERATION =
            new LoggedTunableNumber(
                    "Intake/Arm/MMAccel",
                    0.0); // TODO: tune safe arm acceleration (mechanism rotations/s^2).
    public static final LoggedTunableNumber ARM_MOTION_MAGIC_JERK =
            new LoggedTunableNumber(
                    "Intake/Arm/MMJerk",
                    0.0); // TODO: tune safe arm jerk (mechanism rotations/s^3).

    // ==================== Status Signal Update Frequency ====================
    public static final double STATUS_SIGNAL_UPDATE_FREQUENCY =
            50.0; // Hz; TODO: validate telemetry rate and CAN utilization.

    /**
     * Checks if any roller PID gains have changed.
     *
     * @return True if any roller gains changed
     */
    public static boolean hasAnyRollerPIDChanged() {
        return ROLLER_KS.hasChanged(ROLLER_TUNABLE_ID)
                || ROLLER_KV.hasChanged(ROLLER_TUNABLE_ID)
                || ROLLER_KA.hasChanged(ROLLER_TUNABLE_ID)
                || ROLLER_KP.hasChanged(ROLLER_TUNABLE_ID)
                || ROLLER_KI.hasChanged(ROLLER_TUNABLE_ID)
                || ROLLER_KD.hasChanged(ROLLER_TUNABLE_ID);
    }

    /**
     * Checks if any arm PID or Motion Magic gains have changed.
     *
     * @return True if any arm gains changed
     */
    public static boolean hasAnyArmPIDChanged() {
        return ARM_KS.hasChanged(ARM_TUNABLE_ID)
                || ARM_KV.hasChanged(ARM_TUNABLE_ID)
                || ARM_KA.hasChanged(ARM_TUNABLE_ID)
                || ARM_KG.hasChanged(ARM_TUNABLE_ID)
                || ARM_KP.hasChanged(ARM_TUNABLE_ID)
                || ARM_KI.hasChanged(ARM_TUNABLE_ID)
                || ARM_KD.hasChanged(ARM_TUNABLE_ID)
                || ARM_GRAVITY_OFFSET_ROT.hasChanged(ARM_TUNABLE_ID)
                || ARM_MOTION_MAGIC_EXPO_KV.hasChanged(ARM_TUNABLE_ID)
                || ARM_MOTION_MAGIC_EXPO_KA.hasChanged(ARM_TUNABLE_ID)
                || ARM_MOTION_MAGIC_CRUISE_VELOCITY.hasChanged(ARM_TUNABLE_ID)
                || ARM_MOTION_MAGIC_ACCELERATION.hasChanged(ARM_TUNABLE_ID)
                || ARM_MOTION_MAGIC_JERK.hasChanged(ARM_TUNABLE_ID);
    }
}
