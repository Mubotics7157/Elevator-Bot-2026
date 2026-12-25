package frc.robot.subsystems.elevator;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotState;
import frc.robot.util.LoggedTunableNumber;
import org.littletonrobotics.junction.Logger;

/** Controls the 4-level elevator mechanism using AdvantageKit IO layers. */
public class Elevator extends SubsystemBase {
    /** Named height presets for the elevator. */
    public enum ElevatorLevel {
        STOW(ElevatorConstants.STOW_HEIGHT_METERS),
        LEVEL_1(ElevatorConstants.L1_HEIGHT_METERS),
        LEVEL_2(ElevatorConstants.L2_HEIGHT_METERS),
        LEVEL_3(ElevatorConstants.L3_HEIGHT_METERS),
        LEVEL_4(ElevatorConstants.L4_HEIGHT_METERS);

        private final LoggedTunableNumber heightMeters;

        ElevatorLevel(LoggedTunableNumber heightMeters) {
            this.heightMeters = heightMeters;
        }

        public double getHeightMeters() {
            return heightMeters.get();
        }

        /** Converts a numeric level (0 = STOW, 1-4 = LEVEL_1..LEVEL_4) into an enum value. */
        public static ElevatorLevel inputToLevel(int level) {
            return switch (level) {
                case 0 -> STOW;
                case 1 -> LEVEL_1;
                case 2 -> LEVEL_2;
                case 3 -> LEVEL_3;
                case 4 -> LEVEL_4;
                default -> throw new IllegalArgumentException("Invalid elevator level: " + level);
            };
        }
    }

    private final ElevatorIO io;
    private final ElevatorIOInputsAutoLogged inputs = new ElevatorIOInputsAutoLogged();
    private final RobotState robotState;

    private ElevatorLevel targetLevel = ElevatorLevel.STOW;

    public Elevator(ElevatorIO io, RobotState robotState) {
        this.io = io;
        this.robotState = robotState;
    }

    @Override
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Elevator", inputs);

        // Share elevator height with RobotState for centralized telemetry / 3D visualization
        robotState.setElevatorHeightMeters(inputs.positionMeters);

        // Log helpful tuning and debugging telemetry
        Logger.recordOutput("Elevator/TargetLevel", targetLevel.name());
        Logger.recordOutput(
                "Elevator/PositionErrorMeters",
                inputs.positionSetpointMeters - inputs.positionMeters);
        Logger.recordOutput("Elevator/AtSetpoint", isAtSetpoint());

        // Re-apply PID/Motion Magic config only when a tunable value changes on the dashboard
        if (ElevatorConstants.hasAnyPIDChanged()) {
            io.updateConfig();
        }
    }

    /** Commands the elevator to move to one of the named presets (STOW or LEVEL_1..LEVEL_4). */
    public void setLevel(ElevatorLevel level) {
        targetLevel = level;
        io.setPositionMeters(level.getHeightMeters());
    }

    /** Convenience overload for numeric levels (0 = STOW, 1-4 = scoring levels). */
    public void moveLevel(int level) {
        setLevel(ElevatorLevel.inputToLevel(level));
    }

    /** Commands the elevator to an arbitrary height in meters (clamped to soft limits). */
    public void setHeightMeters(double heightMeters) {
        io.setPositionMeters(heightMeters);
    }

    /** Drives the elevator in open-loop voltage control (-12V to +12V) for manual testing. */
    public void runVoltage(double volts) {
        io.setVoltage(volts);
    }

    /** Stops the elevator motor output. */
    public void stop() {
        io.stop();
    }

    /** Resets the encoder to the bottom stop height (0.0 m). */
    public void resetEncoderToBottom() {
        io.resetEncoderPosition(ElevatorConstants.MIN_HEIGHT_METERS);
    }

    /** Resets the encoder to a specific known height in meters. */
    public void resetEncoderPosition(double heightMeters) {
        io.resetEncoderPosition(heightMeters);
    }

    // ==================== Telemetry Getters ====================

    public double getPositionMeters() {
        return inputs.positionMeters;
    }

    public double getVelocityMetersPerSec() {
        return inputs.velocityMetersPerSec;
    }

    public double getSetpointMeters() {
        return inputs.positionSetpointMeters;
    }

    public double getStatorCurrentAmps() {
        return inputs.statorCurrentAmps;
    }

    public double getAppliedVolts() {
        return inputs.appliedVolts;
    }

    public ElevatorLevel getTargetLevel() {
        return targetLevel;
    }

    /** Returns true when the elevator is within tolerance of its current setpoint. */
    public boolean isAtSetpoint() {
        return isAtHeight(
                inputs.positionSetpointMeters, ElevatorConstants.POSITION_TOLERANCE_METERS);
    }

    /** Returns true when the elevator is within {@code toleranceMeters} of {@code targetMeters}. */
    public boolean isAtHeight(double targetMeters, double toleranceMeters) {
        return Math.abs(inputs.positionMeters - targetMeters) < toleranceMeters;
    }
}
