package frc.robot.subsystems.shooter.hood;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotState;
import frc.robot.subsystems.shooter.ShooterSetpoints;
import frc.robot.subsystems.shooter.hood.HoodConstants.HoodSide;
import org.littletonrobotics.junction.Logger;

/**
 * Hood subsystem for shooter angle control. Uses interpolating tree map for distance-based
 * setpoints and Motion Magic for smooth positioning. Supports dual hood configuration via HoodSide.
 */
public class Hood extends SubsystemBase {

    private final HoodIO io;
    private final HoodIOInputsAutoLogged inputs = new HoodIOInputsAutoLogged();
    private final RobotState robotState;
    private final HoodSide side;
    private final String logPrefix;

    /**
     * Creates a new Hood subsystem.
     *
     * @param io The HoodIO implementation
     * @param robotState The shared robot state for 3D visualization
     * @param side The hood side (LEFT or RIGHT)
     */
    public Hood(HoodIO io, RobotState robotState, HoodSide side) {
        this.io = io;
        this.robotState = robotState;
        this.side = side;
        this.logPrefix = "Shooter/" + side.logPrefix + "/Hood/";
    }

    @Override
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs(logPrefix + "Inputs", inputs);

        // Log telemetry
        Logger.recordOutput(logPrefix + "PositionRad", inputs.positionRad);
        Logger.recordOutput(logPrefix + "PositionDeg", Math.toDegrees(inputs.positionRad));
        Logger.recordOutput(logPrefix + "SetpointRad", inputs.setpointRad);
        Logger.recordOutput(logPrefix + "SetpointDeg", Math.toDegrees(inputs.setpointRad));
        Logger.recordOutput(logPrefix + "ErrorRad", inputs.setpointRad - inputs.positionRad);
        Logger.recordOutput(
                logPrefix + "ErrorDeg", Math.toDegrees(inputs.setpointRad - inputs.positionRad));
        Logger.recordOutput(logPrefix + "AtSetpoint", isAtSetpoint());
        Logger.recordOutput(logPrefix + "MotorConnected", inputs.motorConnected);
        Logger.recordOutput(logPrefix + "StatorCurrent", inputs.statorCurrentAmps);

        // Push position to RobotState for centralized 3D visualization
        if (side == HoodSide.LEFT) {
            robotState.setLeftHoodPosition(inputs.positionRad);
        } else {
            robotState.setRightHoodPosition(inputs.positionRad);
        }

        // Check for tunable changes and update config
        if (side.hasAnyPIDChanged() || HoodConstants.hasAnyMotionMagicChanged()) {
            io.updateConfig();
        }
    }

    /**
     * Sets the hood angle based on distance to target.
     *
     * @param distanceMeters Distance to target in meters
     */
    public void setAngleForDistance(double distanceMeters) {
        double angleRad = ShooterSetpoints.HOOD_ANGLE_MAP.get(distanceMeters);
        double offset = ShooterSetpoints.getHoodOffsetRad();
        double adjustedAngleRad = angleRad + offset;
        Logger.recordOutput(logPrefix + "DistanceMeters", distanceMeters);
        Logger.recordOutput(logPrefix + "InterpolatedAngleRad", angleRad);
        Logger.recordOutput(logPrefix + "InterpolatedAngleDeg", Math.toDegrees(angleRad));
        Logger.recordOutput(logPrefix + "OffsetRad", offset);
        setAngle(adjustedAngleRad);
    }

    /**
     * Sets the hood to a specific angle.
     *
     * @param angleRad Target angle in radians
     */
    public void setAngle(double angleRad) {
        // Clamp to valid range
        double clampedAngle =
                MathUtil.clamp(angleRad, HoodConstants.MIN_ANGLE_RAD, HoodConstants.MAX_ANGLE_RAD);
        io.setPosition(clampedAngle);
    }

    /** Stops the hood. */
    public void stop() {
        io.stop();
    }

    /**
     * Checks if the hood is at the target angle.
     *
     * @return True if within tolerance
     */
    public boolean isAtSetpoint() {
        double tolerance = HoodConstants.POSITION_TOLERANCE_RAD.get();
        return Math.abs(inputs.setpointRad - inputs.positionRad) < tolerance;
    }

    /**
     * Gets the current hood angle.
     *
     * @return Angle in radians
     */
    public double getAngleRad() {
        return inputs.positionRad;
    }

    /**
     * Gets the current hood angle in degrees.
     *
     * @return Angle in degrees
     */
    public double getAngleDeg() {
        return Math.toDegrees(inputs.positionRad);
    }

    /**
     * Gets the current angle setpoint.
     *
     * @return Setpoint in radians
     */
    public double getSetpointRad() {
        return inputs.setpointRad;
    }

    /**
     * Gets the current stator current.
     *
     * @return Current in amps
     */
    public double getStatorCurrentAmps() {
        return inputs.statorCurrentAmps;
    }

    /**
     * Checks if the motor is connected.
     *
     * @return True if motor connection is healthy
     */
    public boolean isMotorConnected() {
        return inputs.motorConnected;
    }

    // ==================== ENCODER RESET METHODS ====================

    /**
     * Resets the encoder to the default position. Call this on robot startup to initialize the
     * encoder with the correct offset. Assumes the hood is physically at the default position
     * (MIN_ANGLE_RAD).
     */
    public void resetEncoderToDefault() {
        io.setEncoderPosition(HoodConstants.DEFAULT_POSITION_RAD);
    }

    /**
     * Sets the encoder to a specific position value.
     *
     * @param positionRad The position in radians to set the encoder to
     */
    public void setEncoderPosition(double positionRad) {
        io.setEncoderPosition(positionRad);
    }

    // ==================== CHARACTERIZATION METHODS ====================

    /**
     * Run open-loop voltage control for characterization.
     *
     * @param volts Voltage to apply to the motor
     */
    public void runVoltage(double volts) {
        io.runVoltage(volts);
    }

    /**
     * Gets the current velocity in rad/s for characterization.
     *
     * @return Velocity in radians per second
     */
    public double getVelocityRadPerSec() {
        return inputs.velocityRadPerSec;
    }
}
