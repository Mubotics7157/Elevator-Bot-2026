package frc.robot.subsystems.shooter.flywheel;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

/** Simulation implementation of FlywheelIO using WPILib DCMotorSim. */
public class FlywheelIOSim implements FlywheelIO {

    private static final double MAX_VOLTAGE = 12.0;
    private static final double SIM_LOOP_PERIOD = 0.02;

    private final DCMotorSim sim;
    private final FlywheelConstants.FlywheelSide side;

    private double appliedVolts = 0.0;
    private double setpointRPM = 0.0;

    public FlywheelIOSim(FlywheelConstants.FlywheelSide side) {
        this.side = side;
        // Create flywheel simulation with Falcon 500 motor
        // Side parameter used for consistency with real hardware, no functional difference in sim
        sim =
                new DCMotorSim(
                        LinearSystemId.createDCMotorSystem(
                                DCMotor.getFalcon500(1),
                                FlywheelConstants.SIM_MOI,
                                FlywheelConstants.GEAR_RATIO),
                        DCMotor.getFalcon500(1));
    }

    @Override
    public void updateInputs(FlywheelIOInputs inputs) {
        // Update simulation
        sim.update(SIM_LOOP_PERIOD);

        inputs.velocityRadPerSec = sim.getAngularVelocityRadPerSec();
        inputs.velocityRPM = Units.radiansPerSecondToRotationsPerMinute(inputs.velocityRadPerSec);
        inputs.appliedVolts = appliedVolts;
        inputs.statorCurrentAmps = sim.getCurrentDrawAmps();
        inputs.motorTemperatureCelsius = 25.0; // Simulated temperature
        inputs.setpointRPM = setpointRPM;
        inputs.motorConnected = true;
    }

    @Override
    public void runVelocityTorqueCurrentFOC(double velocityRPM) {
        setpointRPM = velocityRPM;

        // Simple P control for simulation using side-specific gains
        double currentRPM =
                Units.radiansPerSecondToRotationsPerMinute(sim.getAngularVelocityRadPerSec());
        double error = velocityRPM - currentRPM;
        double kP = side.kP.get();
        double kV = side.kV.get();

        // Feedforward + feedback
        double feedforward = (velocityRPM / 60.0) * kV * 12.0; // Convert to voltage
        double feedback = error * kP * 0.01; // Scale down for voltage

        appliedVolts = MathUtil.clamp(feedforward + feedback, -MAX_VOLTAGE, MAX_VOLTAGE);
        sim.setInputVoltage(appliedVolts);
    }

    @Override
    public void runVelocityDutyCycleBangBang(double velocityRPM) {
        setpointRPM = velocityRPM;

        // Simulate bang-bang: full voltage when below setpoint, zero when above
        double currentRPM =
                Units.radiansPerSecondToRotationsPerMinute(sim.getAngularVelocityRadPerSec());
        if (currentRPM < velocityRPM) {
            appliedVolts = MAX_VOLTAGE;
        } else {
            appliedVolts = 0.0;
        }
        sim.setInputVoltage(appliedVolts);
    }

    @Override
    public void runVelocityTorqueCurrentBangBang(double velocityRPM) {
        // In simulation, same behavior as duty cycle bang-bang
        runVelocityDutyCycleBangBang(velocityRPM);
    }

    @Override
    public void runTorqueCurrent(double torqueCurrentAmps) {
        // Simulate constant torque as proportional voltage (simplified)
        double torqueVoltage =
                (torqueCurrentAmps / FlywheelConstants.TORQUE_CURRENT_PEAK_AMPS.get())
                        * MAX_VOLTAGE;
        appliedVolts = MathUtil.clamp(torqueVoltage, 0.0, MAX_VOLTAGE);
        sim.setInputVoltage(appliedVolts);
    }

    @Override
    public void stop() {
        setpointRPM = 0.0;
        appliedVolts = 0.0;
        sim.setInputVoltage(0.0);
    }

    @Override
    public void runVoltage(double volts) {
        appliedVolts = MathUtil.clamp(volts, -MAX_VOLTAGE, MAX_VOLTAGE);
        sim.setInputVoltage(appliedVolts);
    }

    @Override
    public void updatePIDConfig() {
        // No action needed for simulation - gains read directly in setVelocity
    }
}
