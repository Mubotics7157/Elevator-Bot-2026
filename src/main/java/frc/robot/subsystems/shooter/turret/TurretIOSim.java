package frc.robot.subsystems.shooter.turret;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.robot.subsystems.shooter.turret.TurretConstants.TurretSide;

/**
 * Simulation implementation of TurretIO. Uses WPILib's physics simulation for realistic turret
 * behavior during testing. Supports multiple turrets via TurretSide configuration.
 */
public class TurretIOSim implements TurretIO {

    private static final double MAX_VOLTAGE = 12.0;

    private final DCMotorSim turretSim;
    private final PIDController simController;
    private final TurretSide side;
    private final double sensorForwardSoftLimitRad;
    private final double sensorReverseSoftLimitRad;

    private double appliedVolts = 0.0;
    private double positionSetpointRad = 0.0;
    private double velocitySetpointRadPerSec = 0.0;

    /**
     * Creates a new TurretIOSim for the specified turret side.
     *
     * @param side The turret side (LEFT or RIGHT) for identification and logging
     */
    public TurretIOSim(TurretSide side) {
        this.side = side;
        sensorForwardSoftLimitRad =
                TurretConstants.getForwardSoftLimitRad(side) - side.aimZeroOffsetRad;
        sensorReverseSoftLimitRad =
                TurretConstants.getReverseSoftLimitRad(side) - side.aimZeroOffsetRad;
        // Create motor simulation with Kraken X60 characteristics
        turretSim =
                new DCMotorSim(
                        LinearSystemId.createDCMotorSystem(
                                DCMotor.getKrakenX60(1),
                                TurretConstants.SIM_MOI,
                                TurretConstants.TURRET_GEAR_RATIO),
                        DCMotor.getKrakenX60(1));

        // Simple PID for simulation (not the same as hardware PID, just for physics)
        simController = new PIDController(10.0, 0.0, 0.5);
    }

    @Override
    public void updateInputs(TurretIOInputs inputs) {
        // Update physics simulation
        turretSim.update(TurretConstants.SIM_LOOP_PERIOD);

        // Sim state is raw sensor-frame turret angle; enforce mapped soft limits.
        double sensorPosRad = turretSim.getAngularPositionRad();
        if (sensorPosRad > sensorForwardSoftLimitRad) {
            turretSim.setState(sensorForwardSoftLimitRad, 0.0);
            sensorPosRad = sensorForwardSoftLimitRad;
        } else if (sensorPosRad < sensorReverseSoftLimitRad) {
            turretSim.setState(sensorReverseSoftLimitRad, 0.0);
            sensorPosRad = sensorReverseSoftLimitRad;
        }

        double rawRotorRotations =
                Units.radiansToRotations(sensorPosRad) * TurretConstants.TURRET_GEAR_RATIO;

        // Populate inputs
        inputs.positionRad = sensorPosRad + side.aimZeroOffsetRad;
        inputs.velocityRadPerSec = turretSim.getAngularVelocityRadPerSec();
        inputs.appliedVolts = appliedVolts;
        inputs.statorCurrentAmps = turretSim.getCurrentDrawAmps();
        inputs.positionSetpointRad = positionSetpointRad;
        inputs.velocitySetpointRadPerSec = velocitySetpointRadPerSec;
        inputs.motorConnected = true; // Always connected in sim
        inputs.motorTemperatureCelsius = 25.0; // Room temperature
        inputs.rawRotorRotations = rawRotorRotations;
    }

    @Override
    public void setPosition(
            double positionRad, double velocitySetpointRadPerSec, double feedforwardAmps) {
        positionSetpointRad = positionRad;
        this.velocitySetpointRadPerSec = velocitySetpointRadPerSec;
        double sensorFrameSetpoint = positionRad - side.aimZeroOffsetRad;

        // Calculate feedback control
        double feedback =
                simController.calculate(turretSim.getAngularPositionRad(), sensorFrameSetpoint);

        // Feedforward is torque-current in hardware; simulation approximates only position
        // feedback.
        appliedVolts = MathUtil.clamp(feedback, -MAX_VOLTAGE, MAX_VOLTAGE);
        turretSim.setInputVoltage(appliedVolts);
    }

    @Override
    public void holdPosition(double positionRad) {
        positionSetpointRad = positionRad;
        velocitySetpointRadPerSec = 0.0;
        appliedVolts = 0.0;
        turretSim.setInputVoltage(0.0);
    }

    @Override
    public void setBrakeMode() {
        appliedVolts = 0.0;
        turretSim.setInputVoltage(0.0);
    }

    @Override
    public void setCoastMode() {
        appliedVolts = 0.0;
        turretSim.setInputVoltage(0.0);
    }

    @Override
    public void stop() {
        appliedVolts = 0.0;
        turretSim.setInputVoltage(0.0);
    }

    @Override
    public void runVoltage(double volts) {
        appliedVolts = MathUtil.clamp(volts, -MAX_VOLTAGE, MAX_VOLTAGE);
        turretSim.setInputVoltage(appliedVolts);
    }

    @Override
    public void zeroEncoder() {
        turretSim.setState(-side.aimZeroOffsetRad, turretSim.getAngularVelocityRadPerSec());
    }

    @Override
    public void setEncoderPosition(double positionRad) {
        turretSim.setState(
                positionRad - side.aimZeroOffsetRad, turretSim.getAngularVelocityRadPerSec());
    }

    /** Get the side this turret IO is configured for. */
    public TurretSide getSide() {
        return side;
    }
}
