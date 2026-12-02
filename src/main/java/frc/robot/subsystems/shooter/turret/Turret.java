package frc.robot.subsystems.shooter.turret;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.filter.Debouncer.DebounceType;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import frc.robot.RobotState;
import frc.robot.subsystems.shooter.turret.TurretConstants.TurretSide;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.Logger;

/**
 * Individual turret class - a pure position controller following Team 254's design. This class
 * accepts setpoints from TurretManager and handles only position control and logging. It has no
 * knowledge of targets, other turrets, or field-relative tracking.
 *
 * <p>This class is NOT a SubsystemBase - it is managed by TurretManager.
 *
 * <p>Features:
 *
 * <ul>
 *   <li>3-layer IO abstraction (Mechanical Advantage style)
 *   <li>Motion Magic position control (Team 254 style)
 *   <li>Comprehensive AdvantageKit logging
 *   <li>Motor disconnect detection with alerts
 * </ul>
 */
public class Turret {

    private final TurretIO io;
    private final TurretIOInputsAutoLogged inputs = new TurretIOInputsAutoLogged();
    private final RobotState robotState;
    private final TurretSide side;
    private final String logPrefix;
    private BooleanSupplier motionAllowedSupplier = () -> true;

    // Motor disconnect detection (Mechanical Advantage style)
    private final Debouncer disconnectDebouncer;
    private final Alert disconnectedAlert;

    /**
     * Creates a new Turret for the specified side.
     *
     * @param io The TurretIO implementation (real or sim)
     * @param robotState The shared robot state for centralized visualization
     * @param side The turret side (LEFT or RIGHT)
     */
    public Turret(TurretIO io, RobotState robotState, TurretSide side) {
        this.io = io;
        this.robotState = robotState;
        this.side = side;
        this.logPrefix = "Shooter/" + side.logPrefix + "/Turret/";

        this.disconnectDebouncer =
                new Debouncer(TurretConstants.DISCONNECT_DEBOUNCE_TIME_SEC, DebounceType.kRising);
        this.disconnectedAlert =
                new Alert(side.logPrefix + " turret motor disconnected!", AlertType.kWarning);
    }

    /** Update inputs and log values. Called by TurretManager.periodic(). */
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs(logPrefix + "Inputs", inputs);

        // Motor disconnect detection
        boolean disconnected = disconnectDebouncer.calculate(!inputs.motorConnected);
        disconnectedAlert.set(disconnected);

        // Log telemetry with side-specific prefix
        Logger.recordOutput(logPrefix + "PositionRad", inputs.positionRad);
        Logger.recordOutput(logPrefix + "PositionDeg", Math.toDegrees(inputs.positionRad));
        Logger.recordOutput(logPrefix + "VelocityRadPerSec", inputs.velocityRadPerSec);
        Logger.recordOutput(
                logPrefix + "VelocitySetpointRadPerSec", inputs.velocitySetpointRadPerSec);
        Logger.recordOutput(logPrefix + "SetpointRad", inputs.positionSetpointRad);
        Logger.recordOutput(logPrefix + "SetpointDeg", Math.toDegrees(inputs.positionSetpointRad));
        Logger.recordOutput(
                logPrefix + "ErrorRad", inputs.positionSetpointRad - inputs.positionRad);
        Logger.recordOutput(
                logPrefix + "ErrorDeg",
                Math.toDegrees(inputs.positionSetpointRad - inputs.positionRad));
        Logger.recordOutput(logPrefix + "AtTarget", isAtTarget());
        Logger.recordOutput(logPrefix + "MotionAllowed", motionAllowedSupplier.getAsBoolean());
        Logger.recordOutput(logPrefix + "MotorConnected", inputs.motorConnected);
        Logger.recordOutput(logPrefix + "StatorCurrent", inputs.statorCurrentAmps);

        // Log 3D pose for AdvantageScope visualization
        // Turret rotates around Z axis, positioned at mounting offset
        Logger.recordOutput(
                logPrefix + "Pose3d",
                new Pose3d(
                        new Translation3d(
                                side.mountingOffset.getX(),
                                side.mountingOffset.getY(),
                                TurretConstants.TURRET_HEIGHT_METERS),
                        new Rotation3d(side.rollOffset, 0.0, inputs.positionRad)));
        // Also log zero pose for reference
        Logger.recordOutput(
                logPrefix + "Zero Pose3d", new Pose3d(0, 0, 0, new Rotation3d(0, 0, 0)));

        // Push position to RobotState for centralized 3D visualization
        if (side == TurretSide.LEFT) {
            robotState.setLeftTurretPosition(inputs.positionRad);
        } else {
            robotState.setRightTurretPosition(inputs.positionRad);
        }

        // Check for tunable changes and update config
        if (side.hasAnyPIDChanged() || TurretConstants.hasAnyMotionMagicChanged()) {
            io.updateConfig();
        }
    }

    // ==================== CONTROL METHODS ====================

    /**
     * Set turret to a robot-relative position with feedforward voltage.
     *
     * @param positionRad The robot-relative position in radians
     * @param velocitySetpointRadPerSec Robot-relative velocity setpoint in rad/s
     * @param feedforwardAmps Feedforward torque-current (amps)
     */
    public void setPosition(
            double positionRad, double velocitySetpointRadPerSec, double feedforwardAmps) {
        if (!motionAllowedSupplier.getAsBoolean()) {
            io.holdPosition(inputs.positionRad);
            return;
        }

        io.setPosition(
                TurretConstants.clampToSoftLimits(side, positionRad),
                velocitySetpointRadPerSec,
                feedforwardAmps);
    }

    /**
     * Holds the turret at its current position using brake torque instead of continuing to chase a
     * nearby setpoint.
     *
     * @param positionRad The mechanism position to hold in radians
     */
    public void holdPosition(double positionRad) {
        double holdPositionRad =
                motionAllowedSupplier.getAsBoolean() ? positionRad : inputs.positionRad;
        io.holdPosition(TurretConstants.clampToSoftLimits(side, holdPositionRad));
    }

    /**
     * Set turret to a robot-relative position with feedforward voltage.
     *
     * @param positionRad The robot-relative position in radians
     * @param feedforwardAmps Feedforward torque-current (amps)
     */
    public void setPosition(double positionRad, double feedforwardAmps) {
        setPosition(positionRad, 0.0, feedforwardAmps);
    }

    /**
     * Set turret to a robot-relative position without feedforward.
     *
     * @param positionRad The robot-relative position in radians
     */
    public void setPosition(double positionRad) {
        setPosition(positionRad, 0.0);
    }

    // ==================== STATE QUERIES ====================

    /**
     * Check if turret is at target position.
     *
     * @return True if position error is within tolerance
     */
    public boolean isAtTarget() {
        return Math.abs(inputs.positionSetpointRad - inputs.positionRad)
                < TurretConstants.POSITION_TOLERANCE_RAD.get();
    }

    /**
     * Get current turret position.
     *
     * @return Position in radians
     */
    public double getPositionRad() {
        return inputs.positionRad;
    }

    /**
     * Get current turret setpoint.
     *
     * @return Setpoint in radians
     */
    public double getSetpointRad() {
        return inputs.positionSetpointRad;
    }

    /**
     * Get current turret velocity.
     *
     * @return Velocity in radians per second
     */
    public double getVelocityRadPerSec() {
        return inputs.velocityRadPerSec;
    }

    /**
     * Get position error.
     *
     * @return Setpoint minus current position in radians
     */
    public double getPositionErrorRad() {
        return inputs.positionSetpointRad - inputs.positionRad;
    }

    /**
     * Check if motor is connected.
     *
     * @return True if motor connection is healthy
     */
    public boolean isMotorConnected() {
        return inputs.motorConnected;
    }

    /**
     * Get the side this turret is configured for.
     *
     * @return The turret side (LEFT or RIGHT)
     */
    public TurretSide getSide() {
        return side;
    }

    /** Stop the turret motor. */
    public void stop() {
        io.stop();
    }

    /** Set brake mode on the motor. */
    public void setBrakeMode() {
        io.setBrakeMode();
    }

    /** Set coast mode on the motor. */
    public void setCoastMode() {
        io.setCoastMode();
    }

    /** Zero the encoder at the current position. */
    public void zeroEncoder() {
        io.zeroEncoder();
    }

    /**
     * Resets the encoder to the default position using the side-specific aim zero offset. Call this
     * on robot startup to initialize the encoder with the correct offset. Assumes the turret is
     * physically pointing forward (robot +X direction).
     *
     * <p>Left turret uses -90 deg, right turret uses +90 deg as the aim zero offset.
     */
    public void resetEncoderToDefault() {
        io.setEncoderPosition(side.aimZeroOffsetRad);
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
        if (!motionAllowedSupplier.getAsBoolean()) {
            io.holdPosition(inputs.positionRad);
            return;
        }
        io.runVoltage(volts);
    }

    /**
     * Sets a supplier that determines whether turret motion is mechanically safe.
     *
     * @param motionAllowedSupplier True when turret commands may move the mechanism
     */
    public void setMotionAllowedSupplier(BooleanSupplier motionAllowedSupplier) {
        this.motionAllowedSupplier = motionAllowedSupplier;
    }
}
