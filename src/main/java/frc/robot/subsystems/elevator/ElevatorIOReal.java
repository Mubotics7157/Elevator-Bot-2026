package frc.robot.subsystems.elevator;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;

/** Real-robot TalonFX implementation of {@link ElevatorIO}. */
public class ElevatorIOReal implements ElevatorIO {
    // Hardware motors (leader runs closed-loop control; follower mirrors the leader)
    private final TalonFX leadMotor;
    private final TalonFX followerMotor;

    // Reusable control requests (avoids creating new objects every 20 ms loop)
    private final MotionMagicVoltage positionRequest = new MotionMagicVoltage(0.0);
    private final VoltageOut voltageRequest = new VoltageOut(0.0);

    // Status signals read from the lead TalonFX
    private final StatusSignal<Angle> position;
    private final StatusSignal<AngularVelocity> velocity;
    private final StatusSignal<Voltage> appliedVolts;
    private final StatusSignal<Current> statorCurrent;
    private final StatusSignal<Current> supplyCurrent;

    // Last commanded height setpoint (for logging)
    private double positionSetpointMeters = 0.0;

    public ElevatorIOReal() {
        leadMotor = new TalonFX(ElevatorConstants.LEAD_MOTOR_ID, ElevatorConstants.CAN_BUS);
        followerMotor = new TalonFX(ElevatorConstants.FOLLOWER_MOTOR_ID, ElevatorConstants.CAN_BUS);

        var config = new TalonFXConfiguration();

        // Brake mode keeps the carriage from slamming down when disabled or stopped
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        config.MotorOutput.Inverted =
                InvertedValue.CounterClockwise_Positive; // TODO: verify positive voltage moves UP.

        // Current limits protect the motors, gearbox, and robot battery
        config.CurrentLimits.StatorCurrentLimit = ElevatorConstants.STATOR_CURRENT_LIMIT;
        config.CurrentLimits.StatorCurrentLimitEnable = true;
        config.CurrentLimits.SupplyCurrentLimit = ElevatorConstants.SUPPLY_CURRENT_LIMIT;
        config.CurrentLimits.SupplyCurrentLimitEnable = true;

        // Convert motor rotations directly into meters of carriage travel
        config.Feedback.SensorToMechanismRatio = ElevatorConstants.MOTOR_ROTATIONS_PER_METER;

        // Software limits prevent the elevator from driving past its physical range
        config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = ElevatorConstants.MIN_HEIGHT_METERS;
        config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
        config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = ElevatorConstants.MAX_HEIGHT_METERS;
        config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;

        // Slot 0 PID + constant gravity compensation for a vertical elevator
        config.Slot0.GravityType = GravityTypeValue.Elevator_Static;
        config.Slot0.kS = ElevatorConstants.KS.get();
        config.Slot0.kV = ElevatorConstants.KV.get();
        config.Slot0.kA = ElevatorConstants.KA.get();
        config.Slot0.kG = ElevatorConstants.KG.get();
        config.Slot0.kP = ElevatorConstants.KP.get();
        config.Slot0.kI = ElevatorConstants.KI.get();
        config.Slot0.kD = ElevatorConstants.KD.get();

        // Motion Magic profile limits (units are meters/s, meters/s^2, meters/s^3)
        config.MotionMagic.MotionMagicCruiseVelocity =
                ElevatorConstants.MOTION_MAGIC_CRUISE_VELOCITY.get();
        config.MotionMagic.MotionMagicAcceleration =
                ElevatorConstants.MOTION_MAGIC_ACCELERATION.get();
        config.MotionMagic.MotionMagicJerk = ElevatorConstants.MOTION_MAGIC_JERK.get();

        leadMotor.getConfigurator().apply(config);
        followerMotor.getConfigurator().apply(config);
        followerMotor.setControl(
                new Follower(
                        ElevatorConstants.LEAD_MOTOR_ID,
                        ElevatorConstants.FOLLOWER_OPPOSED
                                ? MotorAlignmentValue.Opposed
                                : MotorAlignmentValue.Aligned));

        // Cache status signals and configure their CAN update frequency
        position = leadMotor.getPosition();
        velocity = leadMotor.getVelocity();
        appliedVolts = leadMotor.getMotorVoltage();
        statorCurrent = leadMotor.getStatorCurrent();
        supplyCurrent = leadMotor.getSupplyCurrent();

        BaseStatusSignal.setUpdateFrequencyForAll(
                ElevatorConstants.STATUS_SIGNAL_UPDATE_FREQUENCY,
                position,
                velocity,
                appliedVolts,
                statorCurrent,
                supplyCurrent);
        leadMotor.optimizeBusUtilization();
        followerMotor.optimizeBusUtilization();
    }

    @Override
    public void updateInputs(ElevatorIOInputs inputs) {
        BaseStatusSignal.refreshAll(position, velocity, appliedVolts, statorCurrent, supplyCurrent);

        // Because SensorToMechanismRatio = MOTOR_ROTATIONS_PER_METER, raw values are already in m
        inputs.positionMeters = position.getValueAsDouble();
        inputs.velocityMetersPerSec = velocity.getValueAsDouble();
        inputs.appliedVolts = appliedVolts.getValueAsDouble();
        inputs.statorCurrentAmps = statorCurrent.getValueAsDouble();
        inputs.supplyCurrentAmps = supplyCurrent.getValueAsDouble();
        inputs.positionSetpointMeters = positionSetpointMeters;
    }

    @Override
    public void setPositionMeters(double heightMeters) {
        positionSetpointMeters =
                MathUtil.clamp(
                        heightMeters,
                        ElevatorConstants.MIN_HEIGHT_METERS,
                        ElevatorConstants.MAX_HEIGHT_METERS);
        leadMotor.setControl(positionRequest.withPosition(positionSetpointMeters));
    }

    @Override
    public void setVoltage(double volts) {
        leadMotor.setControl(voltageRequest.withOutput(MathUtil.clamp(volts, -12.0, 12.0)));
    }

    @Override
    public void stop() {
        leadMotor.stopMotor();
    }

    @Override
    public void resetEncoderPosition(double heightMeters) {
        leadMotor.setPosition(heightMeters);
    }

    @Override
    public void updateConfig() {
        var slot0 = new Slot0Configs();
        slot0.GravityType = GravityTypeValue.Elevator_Static;
        slot0.kS = ElevatorConstants.KS.get();
        slot0.kV = ElevatorConstants.KV.get();
        slot0.kA = ElevatorConstants.KA.get();
        slot0.kG = ElevatorConstants.KG.get();
        slot0.kP = ElevatorConstants.KP.get();
        slot0.kI = ElevatorConstants.KI.get();
        slot0.kD = ElevatorConstants.KD.get();
        leadMotor.getConfigurator().apply(slot0);

        var motionMagic = new MotionMagicConfigs();
        motionMagic.MotionMagicCruiseVelocity =
                ElevatorConstants.MOTION_MAGIC_CRUISE_VELOCITY.get();
        motionMagic.MotionMagicAcceleration = ElevatorConstants.MOTION_MAGIC_ACCELERATION.get();
        motionMagic.MotionMagicJerk = ElevatorConstants.MOTION_MAGIC_JERK.get();
        leadMotor.getConfigurator().apply(motionMagic);
    }
}
