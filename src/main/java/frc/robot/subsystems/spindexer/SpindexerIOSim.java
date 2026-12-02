package frc.robot.subsystems.spindexer;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

public class SpindexerIOSim implements SpindexerIO {
    private static final double SIM_LOOP_PERIOD = 0.02;
    private static final double MAX_VOLTAGE = 12.0;

    private final DCMotorSim spindexerSim;
    private final DCMotorSim leftFeederSim;
    private final DCMotorSim rightFeederSim;

    private double spindexerAppliedVolts = 0.0;
    private double leftFeederAppliedVolts = 0.0;
    private double rightFeederAppliedVolts = 0.0;
    private double spindexerVelocitySetpoint = 0.0;
    private double leftFeederVelocitySetpoint = 0.0;
    private double rightFeederVelocitySetpoint = 0.0;

    public SpindexerIOSim() {
        spindexerSim =
                new DCMotorSim(
                        LinearSystemId.createDCMotorSystem(
                                DCMotor.getKrakenX60(1),
                                SpindexerConstants.SPINDEXER_MOI,
                                SpindexerConstants.SPINDEXER_GEAR_RATIO),
                        DCMotor.getKrakenX60(1));

        leftFeederSim =
                new DCMotorSim(
                        LinearSystemId.createDCMotorSystem(
                                DCMotor.getKrakenX60(1),
                                SpindexerConstants.FEEDER_MOI,
                                SpindexerConstants.FEEDER_GEAR_RATIO),
                        DCMotor.getKrakenX60(1));

        rightFeederSim =
                new DCMotorSim(
                        LinearSystemId.createDCMotorSystem(
                                DCMotor.getKrakenX60(1),
                                SpindexerConstants.FEEDER_MOI,
                                SpindexerConstants.FEEDER_GEAR_RATIO),
                        DCMotor.getKrakenX60(1));
    }

    @Override
    public void updateInputs(SpindexerIOInputs inputs) {
        spindexerSim.update(SIM_LOOP_PERIOD);
        leftFeederSim.update(SIM_LOOP_PERIOD);
        rightFeederSim.update(SIM_LOOP_PERIOD);

        // Spindexer inputs
        inputs.spindexerVelocity = spindexerSim.getAngularVelocityRadPerSec();
        inputs.spindexerVoltage = spindexerAppliedVolts;
        inputs.spindexerCurrent = spindexerSim.getCurrentDrawAmps();
        inputs.spindexerVelocitySetpoint = spindexerVelocitySetpoint;

        // Left feeder inputs
        inputs.leftFeederVelocity = leftFeederSim.getAngularVelocityRadPerSec();
        inputs.leftFeederVoltage = leftFeederAppliedVolts;
        inputs.leftFeederCurrent = leftFeederSim.getCurrentDrawAmps();
        inputs.leftFeederVelocitySetpoint = leftFeederVelocitySetpoint;

        // Right feeder inputs
        inputs.rightFeederVelocity = rightFeederSim.getAngularVelocityRadPerSec();
        inputs.rightFeederVoltage = rightFeederAppliedVolts;
        inputs.rightFeederCurrent = rightFeederSim.getCurrentDrawAmps();
        inputs.rightFeederVelocitySetpoint = rightFeederVelocitySetpoint;
    }

    @Override
    public void setSpindexerVelocity(double velocityRadPerSec) {
        spindexerVelocitySetpoint = velocityRadPerSec;
        // Simple P controller for velocity in sim
        double error = velocityRadPerSec - spindexerSim.getAngularVelocityRadPerSec();
        spindexerAppliedVolts = MathUtil.clamp(error * 0.1, -MAX_VOLTAGE, MAX_VOLTAGE);
        spindexerSim.setInputVoltage(spindexerAppliedVolts);
    }

    @Override
    public void setLeftFeederVelocity(double velocityRadPerSec) {
        leftFeederVelocitySetpoint = velocityRadPerSec;
        // Simple P controller for velocity in sim
        double error = velocityRadPerSec - leftFeederSim.getAngularVelocityRadPerSec();
        leftFeederAppliedVolts = MathUtil.clamp(error * 0.1, -MAX_VOLTAGE, MAX_VOLTAGE);
        leftFeederSim.setInputVoltage(leftFeederAppliedVolts);
    }

    @Override
    public void setRightFeederVelocity(double velocityRadPerSec) {
        rightFeederVelocitySetpoint = velocityRadPerSec;
        // Simple P controller for velocity in sim
        double error = velocityRadPerSec - rightFeederSim.getAngularVelocityRadPerSec();
        rightFeederAppliedVolts = MathUtil.clamp(error * 0.1, -MAX_VOLTAGE, MAX_VOLTAGE);
        rightFeederSim.setInputVoltage(rightFeederAppliedVolts);
    }

    @Override
    public void setFeedersVelocity(double velocityRadPerSec) {
        setLeftFeederVelocity(velocityRadPerSec);
        setRightFeederVelocity(velocityRadPerSec);
    }

    @Override
    public void stop() {
        spindexerVelocitySetpoint = 0.0;
        leftFeederVelocitySetpoint = 0.0;
        rightFeederVelocitySetpoint = 0.0;
        spindexerAppliedVolts = 0.0;
        leftFeederAppliedVolts = 0.0;
        rightFeederAppliedVolts = 0.0;
        spindexerSim.setInputVoltage(0.0);
        leftFeederSim.setInputVoltage(0.0);
        rightFeederSim.setInputVoltage(0.0);
    }
}
