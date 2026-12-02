package frc.robot.subsystems.shooter.hood;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

/** Simulation implementation of HoodIO using WPILib DCMotorSim. */
public class HoodIOSim implements HoodIO {

    private static final double MAX_VOLTAGE = 12.0;

    private final DCMotorSim sim;
    private final PIDController simController;

    private double appliedVolts = 0.0;
    private double setpointRad = 0.0;

    public HoodIOSim(HoodConstants.HoodSide side) {
        // Create hood simulation with Falcon 500 motor
        // Side parameter used for consistency with real hardware, no functional difference in sim
        sim =
                new DCMotorSim(
                        LinearSystemId.createDCMotorSystem(
                                DCMotor.getFalcon500(1),
                                HoodConstants.SIM_MOI,
                                HoodConstants.GEAR_RATIO),
                        DCMotor.getFalcon500(1));

        // Simple PID for simulation
        simController = new PIDController(10.0, 0.0, 0.5);
    }

    @Override
    public void updateInputs(HoodIOInputs inputs) {
        // Update simulation
        sim.update(HoodConstants.SIM_LOOP_PERIOD);

        // Enforce soft limits in simulation
        double currentPos = sim.getAngularPositionRad();
        if (currentPos > HoodConstants.MAX_ANGLE_RAD) {
            sim.setState(HoodConstants.MAX_ANGLE_RAD, 0.0);
        } else if (currentPos < HoodConstants.MIN_ANGLE_RAD) {
            sim.setState(HoodConstants.MIN_ANGLE_RAD, 0.0);
        }

        inputs.positionRad = sim.getAngularPositionRad();
        inputs.velocityRadPerSec = sim.getAngularVelocityRadPerSec();
        inputs.appliedVolts = appliedVolts;
        inputs.statorCurrentAmps = sim.getCurrentDrawAmps();
        inputs.motorTemperatureCelsius = 25.0; // Simulated temperature
        inputs.setpointRad = setpointRad;
        inputs.motorConnected = true;
    }

    @Override
    public void setPosition(double positionRad) {
        setpointRad = positionRad;

        // Calculate feedback control
        double feedback = simController.calculate(sim.getAngularPositionRad(), positionRad);

        appliedVolts = MathUtil.clamp(feedback, -MAX_VOLTAGE, MAX_VOLTAGE);
        sim.setInputVoltage(appliedVolts);
    }

    @Override
    public void stop() {
        setpointRad = sim.getAngularPositionRad();
        appliedVolts = 0.0;
        sim.setInputVoltage(0.0);
    }

    @Override
    public void runVoltage(double volts) {
        appliedVolts = MathUtil.clamp(volts, -MAX_VOLTAGE, MAX_VOLTAGE);
        sim.setInputVoltage(appliedVolts);
    }

    @Override
    public void updateConfig() {
        // No action needed for simulation - gains read directly in setPosition
    }

    @Override
    public void setEncoderPosition(double positionRad) {
        sim.setState(positionRad, sim.getAngularVelocityRadPerSec());
    }
}
