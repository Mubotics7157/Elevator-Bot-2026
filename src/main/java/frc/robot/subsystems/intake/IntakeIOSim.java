package frc.robot.subsystems.intake;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

public class IntakeIOSim implements IntakeIO {
    private static final double SIM_LOOP_PERIOD =
            0.02; // TODO: keep aligned with robot loop timing.
    private static final double MAX_VOLTAGE =
            12.0; // TODO: verify simulation voltage against robot supply limits.
    private static final double ARM_KP =
            5.0; // TODO: tune simulation position response against the real mechanism.
    private static final double ARM_MOI = 0.01; // TODO: estimate from the assembled intake arm.
    private static final double ROLLER_MOI = 0.001; // TODO: estimate from the assembled rollers.

    private final DCMotorSim rollerSim;
    private final DCMotorSim armSim;

    private double rollerAppliedVolts = 0.0;
    private double armAppliedVolts = 0.0;
    private double rollerVelocitySetpoint = 0.0;
    private double armPositionSetpoint = 0.0;

    public IntakeIOSim() {
        rollerSim =
                new DCMotorSim(
                        LinearSystemId.createDCMotorSystem(
                                DCMotor.getKrakenX60(1),
                                ROLLER_MOI,
                                IntakeConstants.ROLLER_GEAR_RATIO),
                        DCMotor.getKrakenX60(1));
        armSim =
                new DCMotorSim(
                        LinearSystemId.createDCMotorSystem(
                                DCMotor.getKrakenX60(1), ARM_MOI, IntakeConstants.ARM_GEAR_RATIO),
                        DCMotor.getKrakenX60(1));
    }

    @Override
    public void updateInputs(IntakeIOInputs inputs) {
        rollerSim.update(SIM_LOOP_PERIOD);
        armSim.update(SIM_LOOP_PERIOD);

        // Clamp arm position to realistic bounds (DEPLOYED=-1.90 is min, STOWED=0.0 is max)
        double armPos = armSim.getAngularPositionRad();
        if (armPos < IntakeConstants.ARM_DEPLOYED_POSITION) {
            armSim.setState(IntakeConstants.ARM_DEPLOYED_POSITION, 0.0);
        } else if (armPos > IntakeConstants.ARM_STOWED_POSITION) {
            armSim.setState(IntakeConstants.ARM_STOWED_POSITION, 0.0);
        }

        inputs.rollerPosition = rollerSim.getAngularPositionRad();
        inputs.rollerVelocity = rollerSim.getAngularVelocityRadPerSec();
        inputs.rollerVoltage = rollerAppliedVolts;
        inputs.rollerCurrent = rollerSim.getCurrentDrawAmps();

        inputs.armPosition = armSim.getAngularPositionRad();
        inputs.armVelocity = armSim.getAngularVelocityRadPerSec();
        inputs.armVoltage = armAppliedVolts;
        inputs.armCurrent = armSim.getCurrentDrawAmps();

        inputs.rollerVelocitySetpoint = rollerVelocitySetpoint;
        inputs.armPositionSetpoint = armPositionSetpoint;
    }

    @Override
    public void setRollerVelocity(double velocityRadPerSec) {
        rollerVelocitySetpoint = velocityRadPerSec;
        // Simple P controller for velocity in sim
        double error = velocityRadPerSec - rollerSim.getAngularVelocityRadPerSec();
        rollerAppliedVolts = MathUtil.clamp(error * 0.1, -MAX_VOLTAGE, MAX_VOLTAGE);
        rollerSim.setInputVoltage(rollerAppliedVolts);
    }

    @Override
    public void setArmVoltage(double voltage) {
        armAppliedVolts = MathUtil.clamp(voltage, -MAX_VOLTAGE, MAX_VOLTAGE);
        armSim.setInputVoltage(armAppliedVolts);
    }

    @Override
    public void setArmPosition(double positionRad) {
        armPositionSetpoint = positionRad;
        double error = positionRad - armSim.getAngularPositionRad();
        double voltage = error * ARM_KP;
        setArmVoltage(voltage);
    }

    @Override
    public void stopRoller() {
        rollerVelocitySetpoint = 0.0;
        rollerAppliedVolts = 0.0;
        rollerSim.setInputVoltage(0.0);
    }

    @Override
    public void stopArmMotor() {
        setArmVoltage(0.0);
    }

    @Override
    public void setArmEncoderPosition(double positionRad) {
        armSim.setState(positionRad, armSim.getAngularVelocityRadPerSec());
    }
}
