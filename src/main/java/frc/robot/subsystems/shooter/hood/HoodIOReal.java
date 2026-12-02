package frc.robot.subsystems.shooter.hood;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicExpoTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;

/**
 * Phoenix 6 hardware implementation of HoodIO. Uses Motion Magic for smooth position control of the
 * shooter hood. Supports side-specific PID gains.
 */
public class HoodIOReal implements HoodIO {

    // Hardware
    private final TalonFX hoodMotor;
    private final HoodConstants.HoodSide side;

    // Control requests
    private final MotionMagicExpoTorqueCurrentFOC positionRequest =
            new MotionMagicExpoTorqueCurrentFOC(0.0);
    private final VoltageOut voltageRequest = new VoltageOut(0.0);

    // Status signals
    private final StatusSignal<Angle> position;
    private final StatusSignal<AngularVelocity> velocity;
    private final StatusSignal<Voltage> appliedVolts;
    private final StatusSignal<Current> statorCurrent;
    private final StatusSignal<Temperature> motorTemperature;

    // Setpoint tracking
    private double setpointRad = 0.0;

    public HoodIOReal(HoodConstants.HoodSide side) {
        this.side = side;
        hoodMotor = new TalonFX(side.motorCanId, HoodConstants.CAN_BUS);

        // Configure motor
        var config = new TalonFXConfiguration();

        // Motor output
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        config.MotorOutput.Inverted = side.motorInverted;

        // Current limits
        config.CurrentLimits.StatorCurrentLimit = HoodConstants.STATOR_CURRENT_LIMIT;
        config.CurrentLimits.StatorCurrentLimitEnable = true;

        // Configure sensor ratio so closed-loop units and gravity compensation operate in
        // mechanism rotations (not motor rotations).
        config.Feedback.SensorToMechanismRatio = HoodConstants.GEAR_RATIO;

        // Soft limits
        double forwardRotations = Units.radiansToRotations(HoodConstants.MAX_ANGLE_RAD);
        double reverseRotations = Units.radiansToRotations(HoodConstants.MIN_ANGLE_RAD);
        config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = forwardRotations;
        config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = reverseRotations;
        config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
        config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;

        // Motion Magic Expo configuration (required for MotionMagicExpoTorqueCurrentFOC)
        config.MotionMagic.MotionMagicExpo_kV = HoodConstants.MOTION_MAGIC_EXPO_kV.get();
        config.MotionMagic.MotionMagicExpo_kA = HoodConstants.MOTION_MAGIC_EXPO_kA.get();
        config.MotionMagic.MotionMagicCruiseVelocity =
                HoodConstants.MOTION_MAGIC_CRUISE_VELOCITY.get() / HoodConstants.GEAR_RATIO;
        config.MotionMagic.MotionMagicAcceleration =
                HoodConstants.MOTION_MAGIC_ACCELERATION.get() / HoodConstants.GEAR_RATIO;
        config.MotionMagic.MotionMagicJerk =
                HoodConstants.MOTION_MAGIC_JERK.get() / HoodConstants.GEAR_RATIO;

        // PID Slot 0 gains from side-specific tunables
        config.Slot0.kS = side.kS.get();
        config.Slot0.kV = side.kV.get() * HoodConstants.GEAR_RATIO;
        config.Slot0.kA = side.kA.get() * HoodConstants.GEAR_RATIO;
        config.Slot0.kG = side.kG.get();
        config.Slot0.GravityType = GravityTypeValue.Arm_Cosine;
        config.Slot0.GravityArmPositionOffset = side.gravityArmPositionOffsetRot.get();
        config.Slot0.kP = side.kP.get() * HoodConstants.GEAR_RATIO;
        config.Slot0.kI = side.kI.get() * HoodConstants.GEAR_RATIO;
        config.Slot0.kD = side.kD.get() * HoodConstants.GEAR_RATIO;

        hoodMotor.getConfigurator().apply(config);

        // Create status signals
        position = hoodMotor.getPosition();
        velocity = hoodMotor.getVelocity();
        appliedVolts = hoodMotor.getMotorVoltage();
        statorCurrent = hoodMotor.getStatorCurrent();
        motorTemperature = hoodMotor.getDeviceTemp();

        // Configure update frequencies
        BaseStatusSignal.setUpdateFrequencyForAll(
                HoodConstants.STATUS_SIGNAL_UPDATE_FREQUENCY,
                position,
                velocity,
                appliedVolts,
                statorCurrent,
                motorTemperature);

        hoodMotor.optimizeBusUtilization();
    }

    @Override
    public void updateInputs(HoodIOInputs inputs) {
        BaseStatusSignal.refreshAll(
                position, velocity, appliedVolts, statorCurrent, motorTemperature);

        // Convert mechanism rotations to radians
        inputs.positionRad = Units.rotationsToRadians(position.getValueAsDouble());
        inputs.velocityRadPerSec = Units.rotationsToRadians(velocity.getValueAsDouble());
        inputs.appliedVolts = appliedVolts.getValueAsDouble();
        inputs.statorCurrentAmps = statorCurrent.getValueAsDouble();
        inputs.motorTemperatureCelsius = motorTemperature.getValueAsDouble();
        inputs.setpointRad = setpointRad;

        // Check motor connection
        inputs.motorConnected = position.getStatus().isOK();
    }

    @Override
    public void setPosition(double positionRad) {
        setpointRad = positionRad;
        double mechanismRotations = Units.radiansToRotations(positionRad);
        hoodMotor.setControl(positionRequest.withPosition(mechanismRotations));
    }

    @Override
    public void stop() {
        hoodMotor.stopMotor();
    }

    @Override
    public void runVoltage(double volts) {
        hoodMotor.setControl(voltageRequest.withOutput(volts));
    }

    @Override
    public void updateConfig() {
        // Update side-specific PID gains
        var slot0 = new Slot0Configs();
        slot0.kS = side.kS.get();
        slot0.kV = side.kV.get() * HoodConstants.GEAR_RATIO;
        slot0.kA = side.kA.get() * HoodConstants.GEAR_RATIO;
        slot0.kG = side.kG.get();
        slot0.GravityType = GravityTypeValue.Arm_Cosine;
        slot0.GravityArmPositionOffset = side.gravityArmPositionOffsetRot.get();
        slot0.kP = side.kP.get() * HoodConstants.GEAR_RATIO;
        slot0.kI = side.kI.get() * HoodConstants.GEAR_RATIO;
        slot0.kD = side.kD.get() * HoodConstants.GEAR_RATIO;
        hoodMotor.getConfigurator().apply(slot0);

        // Update Motion Magic Expo parameters
        var motionMagic = new MotionMagicConfigs();
        motionMagic.MotionMagicExpo_kV = HoodConstants.MOTION_MAGIC_EXPO_kV.get();
        motionMagic.MotionMagicExpo_kA = HoodConstants.MOTION_MAGIC_EXPO_kA.get();
        motionMagic.MotionMagicCruiseVelocity =
                HoodConstants.MOTION_MAGIC_CRUISE_VELOCITY.get() / HoodConstants.GEAR_RATIO;
        motionMagic.MotionMagicAcceleration =
                HoodConstants.MOTION_MAGIC_ACCELERATION.get() / HoodConstants.GEAR_RATIO;
        motionMagic.MotionMagicJerk =
                HoodConstants.MOTION_MAGIC_JERK.get() / HoodConstants.GEAR_RATIO;
        hoodMotor.getConfigurator().apply(motionMagic);
    }

    @Override
    public void setEncoderPosition(double positionRad) {
        double mechanismRotations = Units.radiansToRotations(positionRad);
        hoodMotor.setPosition(mechanismRotations);
    }
}
