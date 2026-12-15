package frc.robot.subsystems.intake;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicExpoTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.*;

public class IntakeIOReal implements IntakeIO {
    // Hardware
    private final TalonFX rollerMotor;
    private final TalonFX leftRollerMotor;
    private final TalonFX intakeMotor;
    private final TalonFX leftIntakeMotor;

    // Control requests
    private final VelocityTorqueCurrentFOC rollerVelocityRequest =
            new VelocityTorqueCurrentFOC(0.0);
    private final MotionMagicExpoTorqueCurrentFOC positionRequest =
            new MotionMagicExpoTorqueCurrentFOC(0.0);
    private final VoltageOut armVoltageRequest = new VoltageOut(0.0);

    // Status signals - Roller
    private final StatusSignal<Angle> rollerPosition;
    private final StatusSignal<AngularVelocity> rollerVelocity;
    private final StatusSignal<Voltage> rollerAppliedVolts;
    private final StatusSignal<Current> rollerCurrent;

    // Status signals - Arm
    private final StatusSignal<Angle> armPosition;
    private final StatusSignal<AngularVelocity> armVelocity;
    private final StatusSignal<Voltage> armAppliedVolts;
    private final StatusSignal<Current> armCurrent;

    // Setpoint trackings
    private double rollerVelocitySetpoint = 0.0;
    private double armPositionSetpoint = 0.0;

    public IntakeIOReal() {
        // Initialize hardware
        rollerMotor = new TalonFX(IntakeConstants.ROLLER_MOTOR_ID, IntakeConstants.CAN_BUS);
        intakeMotor = new TalonFX(IntakeConstants.INTAKE_ARM_ID, IntakeConstants.CAN_BUS);
        leftIntakeMotor = new TalonFX(IntakeConstants.INTAKE_ARM_ID_LEFT, IntakeConstants.CAN_BUS);
        leftRollerMotor =
                new TalonFX(IntakeConstants.ROLLER_MOTOR_ID_LEFT, IntakeConstants.CAN_PBUS);
        // Configure roller motor
        var rollerConfig = new TalonFXConfiguration();
        rollerConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        rollerConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;

        // Current limits for roller
        rollerConfig.CurrentLimits.StatorCurrentLimit = IntakeConstants.ROLLER_STATOR_CURRENT_LIMIT;
        rollerConfig.CurrentLimits.StatorCurrentLimitEnable = true;
        rollerConfig.Feedback.SensorToMechanismRatio = IntakeConstants.ROLLER_GEAR_RATIO;

        // PID for roller velocity control (Slot 0)
        rollerConfig.Slot0.kS = IntakeConstants.ROLLER_KS.get();
        rollerConfig.Slot0.kV = IntakeConstants.ROLLER_KV.get() * IntakeConstants.ROLLER_GEAR_RATIO;
        rollerConfig.Slot0.kA = IntakeConstants.ROLLER_KA.get() * IntakeConstants.ROLLER_GEAR_RATIO;
        rollerConfig.Slot0.kP = IntakeConstants.ROLLER_KP.get() * IntakeConstants.ROLLER_GEAR_RATIO;
        rollerConfig.Slot0.kI = IntakeConstants.ROLLER_KI.get() * IntakeConstants.ROLLER_GEAR_RATIO;
        rollerConfig.Slot0.kD = IntakeConstants.ROLLER_KD.get() * IntakeConstants.ROLLER_GEAR_RATIO;

        rollerMotor.getConfigurator().apply(rollerConfig);
        leftRollerMotor.setControl(
                new Follower(IntakeConstants.ROLLER_MOTOR_ID, MotorAlignmentValue.Opposed));

        // Configure arm motor
        var armConfig = new TalonFXConfiguration();
        armConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        armConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;

        // Current limits for arm
        armConfig.CurrentLimits.StatorCurrentLimit = IntakeConstants.ARM_STATOR_CURRENT_LIMIT;
        armConfig.CurrentLimits.StatorCurrentLimitEnable = true;

        // Configure sensor ratio so closed-loop units and gravity compensation operate in
        // mechanism rotations (not motor rotations).
        armConfig.Feedback.SensorToMechanismRatio = IntakeConstants.ARM_GEAR_RATIO;

        // Motion Magic Expo configuration (required for MotionMagicExpoTorqueCurrentFOC)
        armConfig.MotionMagic.MotionMagicExpo_kV = IntakeConstants.ARM_MOTION_MAGIC_EXPO_KV.get();
        armConfig.MotionMagic.MotionMagicExpo_kA = IntakeConstants.ARM_MOTION_MAGIC_EXPO_KA.get();
        armConfig.MotionMagic.MotionMagicCruiseVelocity =
                IntakeConstants.ARM_MOTION_MAGIC_CRUISE_VELOCITY.get()
                        / IntakeConstants.ARM_GEAR_RATIO;
        armConfig.MotionMagic.MotionMagicAcceleration =
                IntakeConstants.ARM_MOTION_MAGIC_ACCELERATION.get()
                        / IntakeConstants.ARM_GEAR_RATIO;
        armConfig.MotionMagic.MotionMagicJerk =
                IntakeConstants.ARM_MOTION_MAGIC_JERK.get() / IntakeConstants.ARM_GEAR_RATIO;

        // PID for arm position control (Slot 0)
        armConfig.Slot0.kS = IntakeConstants.ARM_KS.get();
        armConfig.Slot0.kV = IntakeConstants.ARM_KV.get() * IntakeConstants.ARM_GEAR_RATIO;
        armConfig.Slot0.kA = IntakeConstants.ARM_KA.get() * IntakeConstants.ARM_GEAR_RATIO;
        armConfig.Slot0.kG = IntakeConstants.ARM_KG.get();
        armConfig.Slot0.GravityType = GravityTypeValue.Arm_Cosine;
        armConfig.Slot0.GravityArmPositionOffset = IntakeConstants.ARM_GRAVITY_OFFSET_ROT.get();
        armConfig.Slot0.kP = IntakeConstants.ARM_KP.get() * IntakeConstants.ARM_GEAR_RATIO;
        armConfig.Slot0.kI = IntakeConstants.ARM_KI.get() * IntakeConstants.ARM_GEAR_RATIO;
        armConfig.Slot0.kD = IntakeConstants.ARM_KD.get() * IntakeConstants.ARM_GEAR_RATIO;

        intakeMotor.getConfigurator().apply(armConfig);
        leftIntakeMotor.setControl(
                new Follower(IntakeConstants.INTAKE_ARM_ID, MotorAlignmentValue.Opposed));

        // Create status signals - Roller
        rollerPosition = rollerMotor.getPosition();
        rollerVelocity = rollerMotor.getVelocity();
        rollerAppliedVolts = rollerMotor.getMotorVoltage();
        rollerCurrent = rollerMotor.getStatorCurrent();
        // Create status signals - Arm
        armPosition = intakeMotor.getPosition();
        armVelocity = intakeMotor.getVelocity();
        armAppliedVolts = intakeMotor.getMotorVoltage();
        armCurrent = intakeMotor.getStatorCurrent();

        // Configure update frequencies
        BaseStatusSignal.setUpdateFrequencyForAll(
                IntakeConstants.STATUS_SIGNAL_UPDATE_FREQUENCY,
                rollerPosition,
                rollerVelocity,
                rollerAppliedVolts,
                rollerCurrent,
                armPosition,
                armVelocity,
                armAppliedVolts,
                armCurrent);
        rollerMotor.optimizeBusUtilization();
        intakeMotor.optimizeBusUtilization();
        leftRollerMotor.optimizeBusUtilization();
    }

    @Override
    public void updateInputs(IntakeIOInputs inputs) {
        BaseStatusSignal.refreshAll(
                rollerPosition, rollerVelocity, rollerAppliedVolts, rollerCurrent);
        BaseStatusSignal.refreshAll(armPosition, armVelocity, armAppliedVolts, armCurrent);

        // Roller inputs
        inputs.rollerPosition = Units.rotationsToRadians(rollerPosition.getValueAsDouble());
        inputs.rollerVelocity = Units.rotationsToRadians(rollerVelocity.getValueAsDouble());
        inputs.rollerVoltage = rollerAppliedVolts.getValueAsDouble();
        inputs.rollerCurrent = rollerCurrent.getValueAsDouble();

        // Arm inputs
        inputs.armPosition = Units.rotationsToRadians(armPosition.getValueAsDouble());
        inputs.armVelocity = Units.rotationsToRadians(armVelocity.getValueAsDouble());
        inputs.armVoltage = armAppliedVolts.getValueAsDouble();
        inputs.armCurrent = armCurrent.getValueAsDouble();

        // Setpoints
        inputs.rollerVelocitySetpoint = rollerVelocitySetpoint;
        inputs.armPositionSetpoint = armPositionSetpoint;
    }

    @Override
    public void setRollerVelocity(double velocityRadPerSec) {
        rollerVelocitySetpoint = velocityRadPerSec;
        double mechanismRotationsPerSec = Units.radiansToRotations(velocityRadPerSec);
        rollerMotor.setControl(rollerVelocityRequest.withVelocity(mechanismRotationsPerSec));
    }

    @Override
    public void setArmVoltage(double voltage) {
        intakeMotor.setControl(armVoltageRequest.withOutput(MathUtil.clamp(voltage, -12.0, 12.0)));
    }

    @Override
    public void setArmPosition(double positionRad) {
        armPositionSetpoint = positionRad;
        double mechanismRotations = Units.radiansToRotations(positionRad);
        intakeMotor.setControl(positionRequest.withPosition(mechanismRotations));
    }

    @Override
    public void stopRoller() {
        rollerVelocitySetpoint = 0.0;
        rollerMotor.stopMotor();
    }

    @Override
    public void stopArmMotor() {
        intakeMotor.stopMotor();
    }

    @Override
    public void updateRollerConfig() {
        var slot0 = new Slot0Configs();
        slot0.kS = IntakeConstants.ROLLER_KS.get();
        slot0.kV = IntakeConstants.ROLLER_KV.get() * IntakeConstants.ROLLER_GEAR_RATIO;
        slot0.kA = IntakeConstants.ROLLER_KA.get() * IntakeConstants.ROLLER_GEAR_RATIO;
        slot0.kP = IntakeConstants.ROLLER_KP.get() * IntakeConstants.ROLLER_GEAR_RATIO;
        slot0.kI = IntakeConstants.ROLLER_KI.get() * IntakeConstants.ROLLER_GEAR_RATIO;
        slot0.kD = IntakeConstants.ROLLER_KD.get() * IntakeConstants.ROLLER_GEAR_RATIO;
        rollerMotor.getConfigurator().apply(slot0);
    }

    @Override
    public void updateArmConfig() {
        // Update arm PID gains
        var slot0 = new Slot0Configs();
        slot0.kS = IntakeConstants.ARM_KS.get();
        slot0.kV = IntakeConstants.ARM_KV.get() * IntakeConstants.ARM_GEAR_RATIO;
        slot0.kA = IntakeConstants.ARM_KA.get() * IntakeConstants.ARM_GEAR_RATIO;
        slot0.kG = IntakeConstants.ARM_KG.get();
        slot0.GravityType = GravityTypeValue.Arm_Cosine;
        slot0.GravityArmPositionOffset = IntakeConstants.ARM_GRAVITY_OFFSET_ROT.get();
        slot0.kP = IntakeConstants.ARM_KP.get() * IntakeConstants.ARM_GEAR_RATIO;
        slot0.kI = IntakeConstants.ARM_KI.get() * IntakeConstants.ARM_GEAR_RATIO;
        slot0.kD = IntakeConstants.ARM_KD.get() * IntakeConstants.ARM_GEAR_RATIO;
        intakeMotor.getConfigurator().apply(slot0);

        // Update Motion Magic Expo parameters
        var motionMagic = new MotionMagicConfigs();
        motionMagic.MotionMagicExpo_kV = IntakeConstants.ARM_MOTION_MAGIC_EXPO_KV.get();
        motionMagic.MotionMagicExpo_kA = IntakeConstants.ARM_MOTION_MAGIC_EXPO_KA.get();
        motionMagic.MotionMagicCruiseVelocity =
                IntakeConstants.ARM_MOTION_MAGIC_CRUISE_VELOCITY.get()
                        / IntakeConstants.ARM_GEAR_RATIO;
        motionMagic.MotionMagicAcceleration =
                IntakeConstants.ARM_MOTION_MAGIC_ACCELERATION.get()
                        / IntakeConstants.ARM_GEAR_RATIO;
        motionMagic.MotionMagicJerk =
                IntakeConstants.ARM_MOTION_MAGIC_JERK.get() / IntakeConstants.ARM_GEAR_RATIO;
        intakeMotor.getConfigurator().apply(motionMagic);
    }

    @Override
    public void setArmEncoderPosition(double positionRad) {
        double mechanismRotations = Units.radiansToRotations(positionRad);
        intakeMotor.setPosition(mechanismRotations);
    }
}
