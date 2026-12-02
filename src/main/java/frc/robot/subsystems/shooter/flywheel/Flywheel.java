package frc.robot.subsystems.shooter.flywheel;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.shooter.ShooterSetpoints;
import frc.robot.subsystems.shooter.flywheel.FlywheelConstants.FlywheelSide;
import org.littletonrobotics.junction.Logger;

/**
 * Flywheel subsystem with phase-based control for consistent ball launches.
 *
 * <p>Control phases:
 *
 * <ul>
 *   <li>STARTUP: Bang-bang duty cycle for fast spin-up
 *   <li>IDLE: Bang-bang torque-current for consistent idle (then transitions to FOC)
 *   <li>BALL: Constant torque-current during ball contact for consistent exit velocity
 *   <li>RECOVERY: Bang-bang duty cycle for fast recovery after ball launch
 * </ul>
 */
public class Flywheel extends SubsystemBase {

    /** Control phases for the flywheel state machine. */
    private enum ControlPhase {
        DISABLED,
        STARTUP,
        IDLE,
        BALL,
        RECOVERY
    }

    private final FlywheelIO io;
    private final FlywheelIOInputsAutoLogged inputs = new FlywheelIOInputsAutoLogged();
    private final FlywheelSide side;
    private final String logPrefix;

    private double targetVelocityRPM = 0.0;
    private boolean enabled = false;
    private boolean manualVoltageOverride = false;

    // Phase controller state
    private ControlPhase phase = ControlPhase.DISABLED;
    private double phaseStartTimestampSec = 0.0;
    private double previousVelocityRPM = 0.0;
    private boolean previousLaunchActive = false;
    private boolean launchActive = false;

    /**
     * Creates a new Flywheel subsystem.
     *
     * @param io Flywheel IO implementation
     * @param side Flywheel side
     */
    public Flywheel(FlywheelIO io, FlywheelSide side) {
        this.io = io;
        this.side = side;
        this.logPrefix = "Shooter/" + side.logPrefix + "/Flywheel/";
    }

    @Override
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs(logPrefix + "Inputs", inputs);

        // Check for tunable changes and update config.
        if (side.hasAnyPIDChanged()) {
            io.updatePIDConfig();
        }

        if (manualVoltageOverride) {
            logTelemetry();
            return;
        }

        if (!enabled || targetVelocityRPM <= 1e-3) {
            io.stop();
            phase = ControlPhase.DISABLED;
        } else {
            runPhaseController(launchActive);
        }

        // Store previous state for next cycle
        previousVelocityRPM = inputs.velocityRPM;
        previousLaunchActive = launchActive;

        logTelemetry();
    }

    /**
     * Runs the phase-based flywheel controller.
     *
     * @param launchActive Whether a launch is actively occurring
     */
    private void runPhaseController(boolean launchActive) {
        switch (phase) {
            case DISABLED:
                transitionTo(ControlPhase.STARTUP);
                io.runVelocityDutyCycleBangBang(targetVelocityRPM);
                break;

            case STARTUP:
                io.runVelocityDutyCycleBangBang(targetVelocityRPM);
                if (isNearTarget(FlywheelConstants.STARTUP_READY_RPM.get())) {
                    transitionTo(ControlPhase.IDLE);
                }
                break;

            case IDLE:
                // Use torque-current bang-bang initially, then transition to FOC for consistent
                // idle
                io.runVelocityTorqueCurrentFOC(targetVelocityRPM);

                // Detect ball entry by launch rising edge or sudden velocity drop
                boolean launchRisingEdge = launchActive && !previousLaunchActive;
                boolean ballEntryByVelocityDrop =
                        launchActive
                                && (previousVelocityRPM - inputs.velocityRPM)
                                        > FlywheelConstants.BALL_ENTRY_DROP_RPM.get();

                if (launchRisingEdge || ballEntryByVelocityDrop) {
                    transitionTo(ControlPhase.BALL);
                }
                break;

            case BALL:
                // Apply constant torque for consistent ball exit velocity
                io.runTorqueCurrent(FlywheelConstants.BALL_TORQUE_CURRENT_AMPS.get());

                if (Timer.getFPGATimestamp() - phaseStartTimestampSec
                        >= FlywheelConstants.BALL_PHASE_DURATION_SEC.get()) {
                    transitionTo(ControlPhase.RECOVERY);
                }
                break;

            case RECOVERY:
                io.runVelocityDutyCycleBangBang(targetVelocityRPM);
                if (isNearTarget(FlywheelConstants.RECOVERY_READY_RPM.get())) {
                    transitionTo(ControlPhase.IDLE);
                }
                break;
        }
    }

    /**
     * Transitions to a new control phase.
     *
     * @param newPhase The phase to transition to
     */
    private void transitionTo(ControlPhase newPhase) {
        phase = newPhase;
        phaseStartTimestampSec = Timer.getFPGATimestamp();
    }

    /**
     * Checks if velocity is within a tolerance of the target.
     *
     * @param toleranceRPM The tolerance in RPM
     * @return True if within tolerance
     */
    private boolean isNearTarget(double toleranceRPM) {
        return Math.abs(targetVelocityRPM - inputs.velocityRPM) < toleranceRPM;
    }

    private void logTelemetry() {
        Logger.recordOutput(logPrefix + "VelocityRPM", inputs.velocityRPM);
        Logger.recordOutput(logPrefix + "SetpointRPM", targetVelocityRPM);
        Logger.recordOutput(logPrefix + "ErrorRPM", targetVelocityRPM - inputs.velocityRPM);
        Logger.recordOutput(logPrefix + "AtSetpoint", isAtSetpoint());
        Logger.recordOutput(logPrefix + "MotorConnected", inputs.motorConnected);
        Logger.recordOutput(logPrefix + "StatorCurrent", inputs.statorCurrentAmps);
        Logger.recordOutput(logPrefix + "Enabled", enabled);
        Logger.recordOutput(logPrefix + "ManualVoltageOverride", manualVoltageOverride);
        Logger.recordOutput(logPrefix + "ControlPhase", phase.name());
        Logger.recordOutput(logPrefix + "LaunchActive", launchActive);
    }

    /**
     * Sets the flywheel velocity based on distance to target.
     *
     * @param distanceMeters Distance to target in meters
     */
    public void setVelocityForDistance(double distanceMeters) {
        double velocityRPM = ShooterSetpoints.FLYWHEEL_VELOCITY_MAP.get(distanceMeters);
        double offset = ShooterSetpoints.getFlywheelOffsetRPM();
        double adjustedVelocityRPM = velocityRPM + offset;
        Logger.recordOutput(logPrefix + "DistanceMeters", distanceMeters);
        Logger.recordOutput(logPrefix + "InterpolatedRPM", velocityRPM);
        Logger.recordOutput(logPrefix + "OffsetRPM", offset);
        setVelocity(adjustedVelocityRPM);
    }

    /**
     * Sets the flywheel target velocity.
     *
     * @param velocityRPM Target velocity in RPM
     */
    public void setVelocity(double velocityRPM) {
        targetVelocityRPM = Math.max(0.0, velocityRPM);
        enabled = targetVelocityRPM > 1e-3;
        manualVoltageOverride = false;

        if (!enabled) {
            io.stop();
        }
    }

    /** Stops the flywheel. */
    public void stop() {
        enabled = false;
        targetVelocityRPM = 0.0;
        manualVoltageOverride = false;
        launchActive = false;
        phase = ControlPhase.DISABLED;
        io.stop();
    }

    /**
     * Sets the launch active state. When true, the flywheel will transition to ball phase upon
     * detecting ball entry (via velocity drop or rising edge).
     *
     * @param active Whether a launch is actively occurring
     */
    public void setLaunchActive(boolean active) {
        this.launchActive = active;
    }

    /**
     * Gets the current control phase.
     *
     * @return The current control phase
     */
    public ControlPhase getControlPhase() {
        return phase;
    }

    /**
     * Checks if the flywheel is at the target velocity.
     *
     * @return True if within tolerance
     */
    public boolean isAtSetpoint() {
        double tolerance = FlywheelConstants.VELOCITY_TOLERANCE_RPM.get();
        return Math.abs(targetVelocityRPM - inputs.velocityRPM) < tolerance;
    }

    /**
     * Gets the current flywheel velocity.
     *
     * @return Velocity in RPM
     */
    public double getVelocityRPM() {
        return inputs.velocityRPM;
    }

    /**
     * Gets the active target velocity.
     *
     * @return Target setpoint in RPM
     */
    public double getSetpointRPM() {
        return targetVelocityRPM;
    }

    /**
     * Gets the velocity recovery ratio - how close the flywheel is to its target velocity. Returns
     * 1.0 when at or above setpoint, 0.0 when stopped, and linearly interpolated between. This is
     * useful for proportionally scaling feeder speed to allow flywheel recovery.
     *
     * @return Recovery ratio from 0.0 to 1.0
     */
    public double getVelocityRecoveryRatio() {
        if (targetVelocityRPM <= 1e-3) {
            return 1.0; // No target, consider fully recovered
        }
        double ratio = inputs.velocityRPM / targetVelocityRPM;
        return Math.max(0.0, Math.min(1.0, ratio));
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

    // ==================== CHARACTERIZATION METHODS ====================

    /**
     * Run open-loop voltage control for characterization.
     *
     * @param volts Voltage to apply to the motor
     */
    public void runVoltage(double volts) {
        enabled = false;
        targetVelocityRPM = 0.0;
        manualVoltageOverride = true;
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
