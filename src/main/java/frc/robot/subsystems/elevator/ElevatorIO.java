package frc.robot.subsystems.elevator;

import org.littletonrobotics.junction.AutoLog;

/** Hardware abstraction interface for the Elevator subsystem (real TalonFX or physics sim). */
public interface ElevatorIO {
    @AutoLog
    class ElevatorIOInputs {
        public double positionMeters = 0.0;
        public double velocityMetersPerSec = 0.0;
        public double appliedVolts = 0.0;
        public double statorCurrentAmps = 0.0;
        public double supplyCurrentAmps = 0.0;
        public double positionSetpointMeters = 0.0;
    }

    /** Reads the latest sensor values from hardware or simulation into {@code inputs}. */
    default void updateInputs(ElevatorIOInputs inputs) {}

    /** Commands the elevator to move to and hold {@code heightMeters} using closed-loop control. */
    default void setPositionMeters(double heightMeters) {}

    /** Drives the elevator in open-loop voltage mode (-12V to +12V) for manual testing/homing. */
    default void setVoltage(double volts) {}

    /** Stops the elevator motor output (brakes if NeutralMode is Brake). */
    default void stop() {}

    /** Resets the elevator encoder to a known height (e.g., 0.0 m at the bottom hard stop). */
    default void resetEncoderPosition(double heightMeters) {}

    /** Pushes updated PID, feedforward, and Motion Magic constants to the controller. */
    default void updateConfig() {}
}
