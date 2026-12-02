package frc.robot.subsystems.spindexer;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;

public class Spindexer extends SubsystemBase {
    private static final double VELOCITY_THRESHOLD_RAD_PER_SEC = 0.5;

    private final SpindexerIO io;
    private final SpindexerIOInputsAutoLogged inputs = new SpindexerIOInputsAutoLogged();

    public Spindexer(SpindexerIO io) {
        this.io = io;
    }

    @Override
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Spindexer", inputs);

        // Log spindexer telemetry
        Logger.recordOutput("Spindexer/SpindexerVelocity", inputs.spindexerVelocity);
        Logger.recordOutput("Spindexer/SpindexerSetpoint", inputs.spindexerVelocitySetpoint);
        Logger.recordOutput(
                "Spindexer/SpindexerVelocityError",
                inputs.spindexerVelocitySetpoint - inputs.spindexerVelocity);

        // Log left feeder telemetry
        Logger.recordOutput("Spindexer/LeftFeederVelocity", inputs.leftFeederVelocity);
        Logger.recordOutput("Spindexer/LeftFeederSetpoint", inputs.leftFeederVelocitySetpoint);
        Logger.recordOutput(
                "Spindexer/LeftFeederVelocityError",
                inputs.leftFeederVelocitySetpoint - inputs.leftFeederVelocity);

        // Log right feeder telemetry
        Logger.recordOutput("Spindexer/RightFeederVelocity", inputs.rightFeederVelocity);
        Logger.recordOutput("Spindexer/RightFeederSetpoint", inputs.rightFeederVelocitySetpoint);
        Logger.recordOutput(
                "Spindexer/RightFeederVelocityError",
                inputs.rightFeederVelocitySetpoint - inputs.rightFeederVelocity);

        // Log running state
        Logger.recordOutput("Spindexer/IsRunning", isRunning());

        // Update configs if tunable values changed
        if (SpindexerConstants.hasAnySpindexerPIDChanged()) {
            io.updateSpindexerConfig();
        }
        if (SpindexerConstants.hasAnyLeftFeederPIDChanged()) {
            io.updateLeftFeederConfig();
        }
        if (SpindexerConstants.hasAnyRightFeederPIDChanged()) {
            io.updateRightFeederConfig();
        }
    }

    /** Set spindexer velocity in rad/s. */
    public void setSpindexerVelocity(double velocityRadPerSec) {
        io.setSpindexerVelocity(velocityRadPerSec);
    }

    /** Set left feeder velocity in rad/s. */
    public void setLeftFeederVelocity(double velocityRadPerSec) {
        io.setLeftFeederVelocity(velocityRadPerSec);
    }

    /** Set right feeder velocity in rad/s. */
    public void setRightFeederVelocity(double velocityRadPerSec) {
        io.setRightFeederVelocity(velocityRadPerSec);
    }

    /** Set both feeders velocity in rad/s. */
    public void setFeedersVelocity(double velocityRadPerSec) {
        io.setFeedersVelocity(velocityRadPerSec);
    }

    /** Stop all motors. */
    public void stop() {
        io.stop();
    }

    // ==================== Telemetry Getters ====================

    public double getSpindexerVelocityRadPerSec() {
        return inputs.spindexerVelocity;
    }

    public double getSpindexerCurrent() {
        return inputs.spindexerCurrent;
    }

    public double getSpindexerVoltage() {
        return inputs.spindexerVoltage;
    }

    public double getLeftFeederVelocityRadPerSec() {
        return inputs.leftFeederVelocity;
    }

    public double getLeftFeederCurrent() {
        return inputs.leftFeederCurrent;
    }

    public double getLeftFeederVoltage() {
        return inputs.leftFeederVoltage;
    }

    public double getRightFeederVelocityRadPerSec() {
        return inputs.rightFeederVelocity;
    }

    public double getRightFeederCurrent() {
        return inputs.rightFeederCurrent;
    }

    public double getRightFeederVoltage() {
        return inputs.rightFeederVoltage;
    }

    /** Check if all motors are running (velocity above threshold). */
    public boolean isRunning() {
        return Math.abs(inputs.spindexerVelocity) > VELOCITY_THRESHOLD_RAD_PER_SEC
                && Math.abs(inputs.leftFeederVelocity) > VELOCITY_THRESHOLD_RAD_PER_SEC
                && Math.abs(inputs.rightFeederVelocity) > VELOCITY_THRESHOLD_RAD_PER_SEC;
    }
}
