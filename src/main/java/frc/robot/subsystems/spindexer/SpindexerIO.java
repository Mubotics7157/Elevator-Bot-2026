package frc.robot.subsystems.spindexer;

import org.littletonrobotics.junction.AutoLog;

public interface SpindexerIO {
    @AutoLog
    class SpindexerIOInputs {
        // Spindexer Motor
        public double spindexerVelocity = 0.0;
        public double spindexerVoltage = 0.0;
        public double spindexerCurrent = 0.0;
        public double spindexerVelocitySetpoint = 0.0;

        // Left Feeder Motor
        public double leftFeederVelocity = 0.0;
        public double leftFeederVoltage = 0.0;
        public double leftFeederCurrent = 0.0;
        public double leftFeederVelocitySetpoint = 0.0;

        // Right Feeder Motor
        public double rightFeederVelocity = 0.0;
        public double rightFeederVoltage = 0.0;
        public double rightFeederCurrent = 0.0;
        public double rightFeederVelocitySetpoint = 0.0;
    }

    /** Update all sensor inputs */
    default void updateInputs(SpindexerIOInputs inputs) {}

    /** Set the spindexer motor velocity in rad/s */
    default void setSpindexerVelocity(double velocityRadPerSec) {}

    /** Set the left feeder motor velocity in rad/s */
    default void setLeftFeederVelocity(double velocityRadPerSec) {}

    /** Set the right feeder motor velocity in rad/s */
    default void setRightFeederVelocity(double velocityRadPerSec) {}

    /** Set both feeder motors velocity in rad/s */
    default void setFeedersVelocity(double velocityRadPerSec) {}

    /** Stop all motors */
    default void stop() {}

    /** Update spindexer motor PID configuration */
    default void updateSpindexerConfig() {}

    /** Update left feeder motor PID configuration */
    default void updateLeftFeederConfig() {}

    /** Update right feeder motor PID configuration */
    default void updateRightFeederConfig() {}
}
