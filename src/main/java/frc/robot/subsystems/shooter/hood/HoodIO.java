package frc.robot.subsystems.shooter.hood;

import org.littletonrobotics.junction.AutoLog;

/**
 * Hardware abstraction interface for the Hood subsystem. Follows Mechanical Advantage's IO pattern
 * with AdvantageKit logging integration.
 */
public interface HoodIO {

    @AutoLog
    class HoodIOInputs {
        // Motor telemetry
        public double positionRad = 0.0;
        public double velocityRadPerSec = 0.0;
        public double appliedVolts = 0.0;
        public double statorCurrentAmps = 0.0;
        public double motorTemperatureCelsius = 0.0;

        // Setpoint tracking
        public double setpointRad = 0.0;

        // Motor health
        public boolean motorConnected = true;
    }

    /** Update all sensor inputs. */
    default void updateInputs(HoodIOInputs inputs) {}

    /**
     * Set hood to Motion Magic position control.
     *
     * @param positionRad Target position in radians
     */
    default void setPosition(double positionRad) {}

    /**
     * Run open-loop voltage control for characterization.
     *
     * @param volts Voltage to apply to the motor
     */
    default void runVoltage(double volts) {}

    /** Stop the hood motor. */
    default void stop() {}

    /** Update PID and Motion Magic configuration from LoggableTunable values. */
    default void updateConfig() {}

    /**
     * Set encoder position to a specific value (for resetting with offset on startup).
     *
     * @param positionRad The position in radians to set the encoder to
     */
    default void setEncoderPosition(double positionRad) {}
}
