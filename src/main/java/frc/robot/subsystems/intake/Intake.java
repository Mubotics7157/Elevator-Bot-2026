package frc.robot.subsystems.intake;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotState;
import frc.robot.subsystems.superstructure.SuperstructureConstants;
import org.littletonrobotics.junction.Logger;

public class Intake extends SubsystemBase {
    private final IntakeIO io;
    private final IntakeIOInputsAutoLogged inputs = new IntakeIOInputsAutoLogged();
    private final RobotState robotState;

    public Intake(IntakeIO io, RobotState robotState) {
        this.io = io;
        this.robotState = robotState;
    }

    @Override
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Intake", inputs);

        // Push arm position to RobotState for centralized 3D visualization
        robotState.setIntakeArmPosition(inputs.armPosition);

        // Log arm position error for tuning
        Logger.recordOutput(
                "Intake/ArmPositionErrorRad", inputs.armPositionSetpoint - inputs.armPosition);
        Logger.recordOutput(
                "Intake/ArmAtSetpoint",
                Math.abs(inputs.armPositionSetpoint - inputs.armPosition)
                        < SuperstructureConstants.ARM_POSITION_TOLERANCE_RAD);

        // Log roller velocity error for tuning
        Logger.recordOutput(
                "Intake/RollerVelocityErrorRadPerSec",
                inputs.rollerVelocitySetpoint - inputs.rollerVelocity);

        Logger.recordOutput("Intake/CurrentPositionRad", inputs.armPosition);
        Logger.recordOutput(
                "Intake/ArmInDeadzone",
                Math.abs(inputs.armPositionSetpoint - inputs.armPosition)
                        < IntakeConstants.ARM_DEADZONE_TOLERANCE_RAD);
        Logger.recordOutput("Intake/TurretClear", isTurretClear());

        // Update configs if tunable values changed
        if (IntakeConstants.hasAnyRollerPIDChanged()) {
            io.updateRollerConfig();
        }
        if (IntakeConstants.hasAnyArmPIDChanged()) {
            io.updateArmConfig();
        }
    }

    // Set roller velocity in rad/s
    public void setRollerVelocity(double velocityRadPerSec) {
        io.setRollerVelocity(velocityRadPerSec);
    }

    // Set arm to a specific position in radians.
    // If the arm is already within the deadzone tolerance, stop the motor
    // to prevent it from continuously pushing against hard stops.
    public void setArmPosition(double positionRad) {
        if (isArmAtPosition(positionRad, IntakeConstants.ARM_DEADZONE_TOLERANCE_RAD)) {
            io.stopArmMotor();
        } else {
            io.setArmPosition(positionRad);
        }
    }

    // Run arm in open-loop voltage control (-12 to +12 volts)
    public void runArmVoltage(double volts) {
        io.setArmVoltage(volts);
    }

    // Deploy the intake arm to deployed position
    public void deployArm() {
        setArmPosition(IntakeConstants.ARM_DEPLOYED_POSITION);
    }

    // Stow the intake arm to stowed position
    public void stowArm() {
        setArmPosition(IntakeConstants.ARM_STOWED_POSITION);
    }

    // GETTERS

    // Roller telemetry
    public double getRollerPositionRad() {
        return inputs.rollerPosition;
    }

    public double getRollerVelocityRadPerSec() {
        return inputs.rollerVelocity;
    }

    public double getRollerCurrent() {
        return inputs.rollerCurrent;
    }

    public double getRollerVoltage() {
        return inputs.rollerVoltage;
    }

    // Arm telemetry
    public double getArmPositionRad() {
        return inputs.armPosition;
    }

    /**
     * Returns whether the intake arm is far enough from stow that turret rotation is mechanically
     * safe.
     */
    public boolean isTurretClear() {
        return getArmPositionRad()
                <= IntakeConstants.ARM_STOWED_POSITION
                        - IntakeConstants.TURRET_CLEARANCE_BLOCKING_WINDOW_RAD;
    }

    public double getArmVelocityRadPerSec() {
        return inputs.armVelocity;
    }

    public double getArmCurrent() {
        return inputs.armCurrent;
    }

    public double getArmVoltage() {
        return inputs.armVoltage;
    }

    // Check if arm is at target position (within tolerance)
    public boolean isArmAtPosition(double targetRad, double toleranceRad) {
        return Math.abs(inputs.armPosition - targetRad) < toleranceRad;
    }

    // Stop all motors
    public void stop() {
        io.stopRoller();
    }

    // Stop arm
    public void stopArm() {
        io.stopArmMotor();
    }

    // ==================== ENCODER RESET METHODS ====================

    /**
     * Resets the arm encoder to the default (stowed) position. Call this on robot startup to
     * initialize the encoder with the correct offset. Assumes the arm is physically at the stowed
     * position.
     */
    public void resetArmEncoderToDefault() {
        io.setArmEncoderPosition(IntakeConstants.ARM_STOWED_POSITION);
    }

    /**
     * Sets the arm encoder to a specific position value.
     *
     * @param positionRad The position in radians to set the arm encoder to
     */
    public void setArmEncoderPosition(double positionRad) {
        io.setArmEncoderPosition(positionRad);
    }
}
