package frc.robot.subsystems.elevator;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ElevatorFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;

/**
 * Simulation implementation of {@link ElevatorIO} using WPILib's physics-based {@link ElevatorSim}.
 */
public class ElevatorIOSim implements ElevatorIO {
    private static final double SIM_LOOP_PERIOD = 0.02;
    private static final double MAX_VOLTAGE = 12.0;

    private final ElevatorSim elevatorSim;
    private final ProfiledPIDController controller;
    private ElevatorFeedforward feedforward;

    private boolean closedLoop = false;
    private double appliedVolts = 0.0;
    private double positionSetpointMeters = ElevatorConstants.MIN_HEIGHT_METERS;

    public ElevatorIOSim() {
        // Effective drum radius accounts for cascade stage multiplier so carriage travel matches
        double effectiveDrumRadiusMeters =
                ElevatorConstants.DRUM_RADIUS_METERS * ElevatorConstants.CARRIAGE_STAGE_MULTIPLIER;

        elevatorSim =
                new ElevatorSim(
                        DCMotor.getKrakenX60(2),
                        ElevatorConstants.GEAR_RATIO,
                        ElevatorConstants.CARRIAGE_MASS_KG,
                        effectiveDrumRadiusMeters,
                        ElevatorConstants.MIN_HEIGHT_METERS,
                        ElevatorConstants.MAX_HEIGHT_METERS,
                        true, // simulateGravity
                        ElevatorConstants.MIN_HEIGHT_METERS);

        controller =
                new ProfiledPIDController(
                        ElevatorConstants.KP.get(),
                        ElevatorConstants.KI.get(),
                        ElevatorConstants.KD.get(),
                        new TrapezoidProfile.Constraints(
                                ElevatorConstants.MOTION_MAGIC_CRUISE_VELOCITY.get(),
                                ElevatorConstants.MOTION_MAGIC_ACCELERATION.get()));
        feedforward =
                new ElevatorFeedforward(
                        ElevatorConstants.KS.get(),
                        ElevatorConstants.KG.get(),
                        ElevatorConstants.KV.get(),
                        ElevatorConstants.KA.get());
    }

    @Override
    public void updateInputs(ElevatorIOInputs inputs) {
        if (closedLoop) {
            double pidOutput =
                    controller.calculate(elevatorSim.getPositionMeters(), positionSetpointMeters);
            double ffOutput = feedforward.calculate(controller.getSetpoint().velocity);
            appliedVolts = MathUtil.clamp(pidOutput + ffOutput, -MAX_VOLTAGE, MAX_VOLTAGE);
        }

        elevatorSim.setInputVoltage(appliedVolts);
        elevatorSim.update(SIM_LOOP_PERIOD);

        inputs.positionMeters = elevatorSim.getPositionMeters();
        inputs.velocityMetersPerSec = elevatorSim.getVelocityMetersPerSecond();
        inputs.appliedVolts = appliedVolts;
        inputs.statorCurrentAmps = elevatorSim.getCurrentDrawAmps();
        inputs.supplyCurrentAmps = elevatorSim.getCurrentDrawAmps();
        inputs.positionSetpointMeters = positionSetpointMeters;
    }

    @Override
    public void setPositionMeters(double heightMeters) {
        if (!closedLoop) {
            controller.reset(
                    elevatorSim.getPositionMeters(), elevatorSim.getVelocityMetersPerSecond());
        }
        closedLoop = true;
        positionSetpointMeters =
                MathUtil.clamp(
                        heightMeters,
                        ElevatorConstants.MIN_HEIGHT_METERS,
                        ElevatorConstants.MAX_HEIGHT_METERS);
    }

    @Override
    public void setVoltage(double volts) {
        closedLoop = false;
        appliedVolts = MathUtil.clamp(volts, -MAX_VOLTAGE, MAX_VOLTAGE);
    }

    @Override
    public void stop() {
        closedLoop = false;
        appliedVolts = 0.0;
    }

    @Override
    public void resetEncoderPosition(double heightMeters) {
        double clampedHeight =
                MathUtil.clamp(
                        heightMeters,
                        ElevatorConstants.MIN_HEIGHT_METERS,
                        ElevatorConstants.MAX_HEIGHT_METERS);
        elevatorSim.setState(clampedHeight, 0.0);
        controller.reset(clampedHeight, 0.0);
    }

    @Override
    public void updateConfig() {
        controller.setPID(
                ElevatorConstants.KP.get(), ElevatorConstants.KI.get(), ElevatorConstants.KD.get());
        controller.setConstraints(
                new TrapezoidProfile.Constraints(
                        ElevatorConstants.MOTION_MAGIC_CRUISE_VELOCITY.get(),
                        ElevatorConstants.MOTION_MAGIC_ACCELERATION.get()));
        feedforward =
                new ElevatorFeedforward(
                        ElevatorConstants.KS.get(),
                        ElevatorConstants.KG.get(),
                        ElevatorConstants.KV.get(),
                        ElevatorConstants.KA.get());
    }
}
