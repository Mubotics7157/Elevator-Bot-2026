package frc.robot.subsystems.shooter;

import frc.robot.dashboard.tuning.TunableValues;
import frc.robot.subsystems.shooter.flywheel.Flywheel;
import frc.robot.subsystems.shooter.hood.Hood;
import frc.robot.subsystems.shooter.hood.HoodConstants;
import frc.robot.subsystems.shooter.turret.Turret;
import frc.robot.subsystems.shooter.turret.TurretConstants.TurretSide;
import org.littletonrobotics.junction.Logger;

/**
 * ShootingUnit bundles a Turret, Hood, and Flywheel into a cohesive shooting system. This composite
 * class simplifies coordination for distance-based shooting.
 *
 * <p>Each robot side (LEFT/RIGHT) has its own complete shooting unit. This class is NOT a
 * SubsystemBase - it's managed by TurretManager.
 *
 * <p>Features:
 *
 * <ul>
 *   <li>Distance-based setpoint coordination
 *   <li>Ready state aggregation
 *   <li>Unified control interface
 * </ul>
 */
public class ShootingUnit {

    private final Turret turret;
    private final Hood hood;
    private final Flywheel flywheel;
    private final TurretSide side;
    private final String logPrefix;

    // Current distance setpoint
    private double targetDistanceMeters = 0.0;
    private boolean shootingEnabled = false;
    private boolean tuningMode = false;

    // Operator override - when true, hood is forced to minimum angle regardless of aiming
    private boolean forceLowestHood = false;

    // Full-field ferry override - when true, hood is forced to MAX angle and flywheel runs at the
    // ferry RPM, overriding distance interpolation and tuning mode (but NOT idle duck or the
    // forceLowestHood emergency override).
    private boolean fullFieldFerryActive = false;

    /**
     * Creates a new ShootingUnit combining turret, hood, and flywheel.
     *
     * @param turret The turret for this unit
     * @param hood The hood for this unit
     * @param flywheel The flywheel for this unit
     * @param side The side identifier (LEFT or RIGHT)
     */
    public ShootingUnit(Turret turret, Hood hood, Flywheel flywheel, TurretSide side) {
        this.turret = turret;
        this.hood = hood;
        this.flywheel = flywheel;
        this.side = side;
        this.logPrefix = "Shooter/" + side.logPrefix + "/";
    }

    /**
     * Set all mechanisms (hood angle and flywheel velocity) based on distance to target. The turret
     * angle must be set separately via trackTarget or trackHub methods.
     *
     * <p>When not actively shooting, the hood stays at its minimum angle. When tuning mode is
     * active, hood and flywheel use dashboard-overridden values instead of the interpolation maps.
     *
     * @param distanceMeters The distance to target in meters
     */
    public void setDistanceSetpoint(double distanceMeters) {
        this.targetDistanceMeters = distanceMeters;

        Logger.recordOutput(logPrefix + "ForceLowestHood", forceLowestHood);
        Logger.recordOutput(logPrefix + "ShootingEnabled", shootingEnabled);
        Logger.recordOutput(logPrefix + "FullFieldFerryActive", fullFieldFerryActive);

        // Hood angle control priority:
        //   1. Force lowest hood - operator emergency override
        //   2. Idle duck - keep the hood stowed any time shooting is disabled
        //   3. Full field ferry - max-angle override while ferry-shooting
        //   4. Tuning mode - dashboard angle override while shooting
        //   5. Normal - interpolation map + operator offset while shooting
        if (forceLowestHood) {
            hood.setAngle(HoodConstants.MIN_ANGLE_RAD);
            Logger.recordOutput(logPrefix + "HoodOverrideSource", "ForceLowest");
        } else if (!shootingEnabled) {
            hood.setAngle(HoodConstants.MIN_ANGLE_RAD);
            Logger.recordOutput(logPrefix + "HoodOverrideSource", "IdleDuck");
        } else if (fullFieldFerryActive) {
            hood.setAngle(ShooterSetpoints.FULL_FIELD_FERRY_HOOD_ANGLE_RAD.get());
            Logger.recordOutput(logPrefix + "HoodOverrideSource", "FullFieldFerry");
        } else if (tuningMode) {
            // Override hood with tunable angle (dashboard value is degrees, convert to radians)
            hood.setAngle(Math.toRadians(TunableValues.shotTuningHoodAngleDeg.get()));
            Logger.recordOutput(logPrefix + "HoodOverrideSource", "TuningMode");
        } else {
            // Normal interpolation-map path with operator offset
            hood.setAngleForDistance(distanceMeters);
            Logger.recordOutput(logPrefix + "HoodOverrideSource", "Normal");
        }

        // Flywheel velocity control only runs while shooting is enabled.
        // Priority: full field ferry > tuning mode > normal distance interpolation.
        if (shootingEnabled) {
            if (fullFieldFerryActive) {
                flywheel.setVelocity(ShooterSetpoints.FULL_FIELD_FERRY_FLYWHEEL_RPM.get());
                Logger.recordOutput(logPrefix + "FlywheelOverrideSource", "FullFieldFerry");
            } else if (tuningMode) {
                flywheel.setVelocity(TunableValues.shotTuningFlywheelRPM.get());
                Logger.recordOutput(logPrefix + "FlywheelOverrideSource", "TuningMode");
            } else {
                flywheel.setVelocityForDistance(distanceMeters);
                Logger.recordOutput(logPrefix + "FlywheelOverrideSource", "Normal");
            }
        } else {
            Logger.recordOutput(logPrefix + "FlywheelOverrideSource", "IdleStopped");
        }

        // Log distance setpoint
        Logger.recordOutput(logPrefix + "TargetDistanceMeters", distanceMeters);
    }

    /**
     * Enable or disable shot tuning mode. When enabled, hood angle and flywheel RPM are read from
     * dashboard tunable values instead of the interpolation maps.
     *
     * @param enabled True to use dashboard-overridden values
     */
    public void setTuningMode(boolean enabled) {
        this.tuningMode = enabled;
    }

    /**
     * Force the hood to its lowest angle, overriding all other hood control (aiming, idle duck,
     * tuning mode). Used as an operator emergency override.
     *
     * @param force True to force minimum hood angle
     */
    public void setForceLowestHood(boolean force) {
        this.forceLowestHood = force;
    }

    /**
     * Activate or deactivate the full-field ferry override. While active, the hood is forced to its
     * maximum angle and the flywheel runs at the ferry RPM, overriding distance-based interpolation
     * and tuning mode. The {@link #setForceLowestHood(boolean)} emergency override and the idle
     * duck (when shooting is disabled) still take precedence.
     *
     * @param active True to enable the full-field ferry override
     */
    public void setFullFieldFerryActive(boolean active) {
        this.fullFieldFerryActive = active;
    }

    /**
     * @return True if the full-field ferry override is currently active.
     */
    public boolean isFullFieldFerryActive() {
        return fullFieldFerryActive;
    }

    /**
     * Enable or disable flywheel spinning for this unit. When disabled, the flywheel is stopped and
     * setDistanceSetpoint will not command flywheel velocity. Hood and turret continue tracking
     * regardless.
     *
     * @param enabled True to allow flywheel to spin at the interpolated velocity
     */
    public void setShootingEnabled(boolean enabled) {
        this.shootingEnabled = enabled;
        if (!enabled) {
            flywheel.stop();
        }
    }

    /**
     * Check if all mechanisms are ready to shoot. This checks:
     *
     * <ul>
     *   <li>Turret is at target angle
     *   <li>Hood is at setpoint angle
     *   <li>Flywheel is at setpoint velocity
     * </ul>
     *
     * @return True if all mechanisms are within tolerance
     */
    public boolean isReadyToShoot() {
        boolean turretReady = turret.isAtTarget();
        boolean hoodReady = hood.isAtSetpoint();
        boolean flywheelReady = flywheel.isAtSetpoint();

        boolean allReady = turretReady && hoodReady && flywheelReady;

        // Log ready states
        Logger.recordOutput(logPrefix + "TurretReady", turretReady);
        Logger.recordOutput(logPrefix + "HoodReady", hoodReady);
        Logger.recordOutput(logPrefix + "FlywheelReady", flywheelReady);
        Logger.recordOutput(logPrefix + "ReadyToShoot", allReady);

        return allReady;
    }

    /**
     * Update turret inputs and logging. Must be called periodically by TurretManager. Hood and
     * Flywheel are SubsystemBase instances and update themselves.
     */
    public void periodic() {
        turret.periodic();
    }

    /** Stop all mechanisms in this shooting unit. */
    public void stop() {
        turret.stop();
        hood.stop();
        flywheel.stop();
    }

    /**
     * Get the turret for this unit.
     *
     * @return The turret instance
     */
    public Turret getTurret() {
        return turret;
    }

    /**
     * Get the hood for this unit.
     *
     * @return The hood instance
     */
    public Hood getHood() {
        return hood;
    }

    /**
     * Get the flywheel for this unit.
     *
     * @return The flywheel instance
     */
    public Flywheel getFlywheel() {
        return flywheel;
    }

    /**
     * Get the side identifier for this unit.
     *
     * @return The side (LEFT or RIGHT)
     */
    public TurretSide getSide() {
        return side;
    }

    /**
     * Get the current target distance setpoint.
     *
     * @return Distance in meters
     */
    public double getTargetDistanceMeters() {
        return targetDistanceMeters;
    }

    /**
     * Get the log prefix for this unit.
     *
     * @return Log prefix string
     */
    public String getLogPrefix() {
        return logPrefix;
    }

    /**
     * Check if the turret motor is connected.
     *
     * @return True if turret motor is healthy
     */
    public boolean isTurretMotorConnected() {
        return turret.isMotorConnected();
    }

    /**
     * Check if the hood motor is connected.
     *
     * @return True if hood motor is healthy
     */
    public boolean isHoodMotorConnected() {
        return hood.isMotorConnected();
    }

    /**
     * Check if the flywheel motor is connected.
     *
     * @return True if flywheel motor is healthy
     */
    public boolean isFlywheelMotorConnected() {
        return flywheel.isMotorConnected();
    }

    /**
     * Check if all motors in this unit are connected.
     *
     * @return True if all motors are healthy
     */
    public boolean areAllMotorsConnected() {
        return isTurretMotorConnected() && isHoodMotorConnected() && isFlywheelMotorConnected();
    }
}
