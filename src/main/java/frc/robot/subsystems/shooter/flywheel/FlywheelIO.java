package frc.robot.subsystems.shooter.flywheel;

import org.littletonrobotics.junction.AutoLog;

/**
 * Hardware abstraction interface for the Flywheel subsystem. Follows Mechanical Advantage's IO
 * pattern with AdvantageKit logging integration.
 */
public interface FlywheelIO {

    @AutoLog
    class FlywheelIOInputs {
        // Motor telemetry
        public double velocityRPM = 0.0;
        public double velocityRadPerSec = 0.0;
        public double appliedVolts = 0.0;
        public double statorCurrentAmps = 0.0;
        public double motorTemperatureCelsius = 0.0;

        // Setpoint tracking
        public double setpointRPM = 0.0;

        // Motor health
        public boolean motorConnected = true;
    }

    /** Update all sensor inputs. */
    default void updateInputs(FlywheelIOInputs inputs) {}

    /**
     * Run VelocityTorqueCurrentFOC control.
     *
     * @param velocityRPM Target velocity in RPM
     */
    default void runVelocityTorqueCurrentFOC(double velocityRPM) {}

    /**
     * Velocity bang-bang using duty cycle output (full on/off authority). Uses extremely high kP to
     * emulate bang-bang behavior for fast spin-up and recovery phases.
     *
     * @param velocityRPM Target velocity in RPM
     */
    default void runVelocityDutyCycleBangBang(double velocityRPM) {}

    /**
     * Velocity bang-bang using torque-current output (constant torque when below setpoint). Used
     * during idle phase to maintain consistent torque independent of voltage fluctuations.
     *
     * @param velocityRPM Target velocity in RPM
     */
    default void runVelocityTorqueCurrentBangBang(double velocityRPM) {}

    /**
     * Constant torque-current control, used during the ball launch phase. Applies consistent torque
     * independent of system voltage for consistent ball exit velocity.
     *
     * @param torqueCurrentAmps Torque current to apply in amps
     */
    default void runTorqueCurrent(double torqueCurrentAmps) {}

    /**
     * Run open-loop voltage control for characterization.
     *
     * @param volts Voltage to apply to the motor
     */
    default void runVoltage(double volts) {}

    /** Stop the flywheel motor. */
    default void stop() {}

    /** Update PID configuration from LoggableTunable values. */
    default void updatePIDConfig() {}
}
