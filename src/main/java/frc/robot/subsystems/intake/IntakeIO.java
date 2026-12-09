package frc.robot.subsystems.intake;

import org.littletonrobotics.junction.AutoLog;

public interface IntakeIO {
    @AutoLog
    class IntakeIOInputs {
        // Roller Motor
        public double rollerCurrent = 0.0;
        public double rollerVoltage = 0.0;
        public double rollerPosition = 0.0;
        public double rollerVelocity = 0.0;
        public double rollerVelocitySetpoint = 0.0;

        // Arm Motor
        public double armCurrent = 0.0;
        public double armVoltage = 0.0;
        public double armPosition = 0.0;
        public double armVelocity = 0.0;
        public double armPositionSetpoint = 0.0;
    }

    default void updateInputs(IntakeIOInputs inputs) {}

    default void setRollerVelocity(double velocityRadPerSec) {}

    default void setArmVoltage(double voltage) {}

    default void setArmPosition(double positionRad) {}

    default void stopRoller() {}

    default void stopArmMotor() {}

    default void updateRollerConfig() {}

    default void updateArmConfig() {}

    /**
     * Set arm encoder position to a specific value (for resetting with offset on startup).
     *
     * @param positionRad The position in radians to set the arm encoder to
     */
    default void setArmEncoderPosition(double positionRad) {}
}
