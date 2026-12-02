package frc.robot.subsystems.shooter.turret;

import org.littletonrobotics.junction.AutoLog;

/**
 * Hardware abstraction interface for the Turret subsystem. Follows Mechanical Advantage's IO
 * pattern with AdvantageKit logging integration.
 */
public interface TurretIO {

    @AutoLog
    class TurretIOInputs {
        // Motor telemetry
        public double positionRad = 0.0; // Turret position in radians
        public double velocityRadPerSec = 0.0; // Turret velocity in rad/s
        public double appliedVolts = 0.0; // Motor applied voltage
        public double statorCurrentAmps = 0.0; // Stator current

        // Setpoint tracking
        public double positionSetpointRad = 0.0; // Target position
        public double velocitySetpointRadPerSec = 0.0; // Motion profile velocity

        // Motor health
        public boolean motorConnected = true; // Motor connection status
        public double motorTemperatureCelsius = 0.0;

        // Raw encoder for debugging
        public double rawRotorRotations = 0.0; // Raw motor position in rotations
    }

    /** Update all sensor inputs. */
    default void updateInputs(TurretIOInputs inputs) {}

    /**
     * Set turret to Motion Magic position control.
     *
     * @param positionRad Target position in radians
     * @param velocitySetpointRadPerSec Target velocity in rad/s (for logging/feedforward context)
     * @param feedforwardAmps Feedforward torque-current (amps)
     */
    default void setPosition(
            double positionRad, double velocitySetpointRadPerSec, double feedforwardAmps) {}

    /**
     * Holds the turret in place without continuing closed-loop corrections toward a moving
     * setpoint. Implementations should keep brake torque active and log the held position.
     *
     * @param positionRad Mechanism position being held
     */
    default void holdPosition(double positionRad) {}

    /**
     * Backwards-compatible position API without velocity setpoint.
     *
     * @param positionRad Target position in radians
     * @param feedforwardAmps Feedforward torque-current (amps)
     */
    default void setPosition(double positionRad, double feedforwardAmps) {
        setPosition(positionRad, 0.0, feedforwardAmps);
    }

    /** Set turret position without feedforward. */
    default void setPosition(double positionRad) {
        setPosition(positionRad, 0.0);
    }

    /** Set motor to brake mode. */
    default void setBrakeMode() {}

    /** Set motor to coast mode. */
    default void setCoastMode() {}

    /** Stop the motor. */
    default void stop() {}

    /**
     * Run open-loop voltage control for characterization.
     *
     * @param volts Voltage to apply to the motor
     */
    default void runVoltage(double volts) {}

    /** Zero the turret encoder at current position. */
    default void zeroEncoder() {}

    /** Set encoder to specific value. */
    default void setEncoderPosition(double positionRad) {}

    /** Update PID and Motion Magic configuration from LoggableTunable values. */
    default void updateConfig() {}
}
