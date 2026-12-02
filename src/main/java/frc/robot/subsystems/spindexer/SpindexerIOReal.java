package frc.robot.subsystems.spindexer;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;

public class SpindexerIOReal implements SpindexerIO {
    // Hardware
    private final TalonFX spindexerMotor;
    private final TalonFX leftFeederMotor;
    private final TalonFX rightFeederMotor;

    // Control requests
    private final VelocityTorqueCurrentFOC spindexerVelocityRequest =
            new VelocityTorqueCurrentFOC(0.0);
    private final VelocityTorqueCurrentFOC leftFeederVelocityRequest =
            new VelocityTorqueCurrentFOC(0.0);
    private final VelocityTorqueCurrentFOC rightFeederVelocityRequest =
            new VelocityTorqueCurrentFOC(0.0);

    // Status signals - Spindexer
    private final StatusSignal<AngularVelocity> spindexerVelocity;
    private final StatusSignal<Voltage> spindexerAppliedVolts;
    private final StatusSignal<Current> spindexerCurrent;

    // Status signals - Left Feeder
    private final StatusSignal<AngularVelocity> leftFeederVelocity;
    private final StatusSignal<Voltage> leftFeederAppliedVolts;
    private final StatusSignal<Current> leftFeederCurrent;

    // Status signals - Right Feeder
    private final StatusSignal<AngularVelocity> rightFeederVelocity;
    private final StatusSignal<Voltage> rightFeederAppliedVolts;
    private final StatusSignal<Current> rightFeederCurrent;

    // Setpoint tracking
    private double spindexerVelocitySetpoint = 0.0;
    private double leftFeederVelocitySetpoint = 0.0;
    private double rightFeederVelocitySetpoint = 0.0;

    public SpindexerIOReal() {
        // Initialize hardware
        spindexerMotor =
                new TalonFX(SpindexerConstants.SPINDEXER_MOTOR_ID, SpindexerConstants.CAN_BUS);
        leftFeederMotor =
                new TalonFX(SpindexerConstants.LEFT_FEEDER_MOTOR_ID, SpindexerConstants.CAN_BUS);
        rightFeederMotor =
                new TalonFX(SpindexerConstants.RIGHT_FEEDER_MOTOR_ID, SpindexerConstants.CAN_BUS);

        // Configure spindexer motor
        var spindexerConfig = new TalonFXConfiguration();
        spindexerConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        spindexerConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
        spindexerConfig.CurrentLimits.StatorCurrentLimit =
                SpindexerConstants.SPINDEXER_STATOR_CURRENT_LIMIT;
        spindexerConfig.CurrentLimits.StatorCurrentLimitEnable = true;
        spindexerConfig.Feedback.SensorToMechanismRatio = SpindexerConstants.SPINDEXER_GEAR_RATIO;

        // Spindexer PID (Slot 0)
        spindexerConfig.Slot0.kS = SpindexerConstants.SPINDEXER_KS.get();
        spindexerConfig.Slot0.kV =
                SpindexerConstants.SPINDEXER_KV.get() * SpindexerConstants.SPINDEXER_GEAR_RATIO;
        spindexerConfig.Slot0.kA =
                SpindexerConstants.SPINDEXER_KA.get() * SpindexerConstants.SPINDEXER_GEAR_RATIO;
        spindexerConfig.Slot0.kP =
                SpindexerConstants.SPINDEXER_KP.get() * SpindexerConstants.SPINDEXER_GEAR_RATIO;
        spindexerConfig.Slot0.kI =
                SpindexerConstants.SPINDEXER_KI.get() * SpindexerConstants.SPINDEXER_GEAR_RATIO;
        spindexerConfig.Slot0.kD =
                SpindexerConstants.SPINDEXER_KD.get() * SpindexerConstants.SPINDEXER_GEAR_RATIO;

        spindexerMotor.getConfigurator().apply(spindexerConfig);

        // Configure left feeder motor
        var leftFeederConfig = new TalonFXConfiguration();
        leftFeederConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        leftFeederConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
        leftFeederConfig.CurrentLimits.StatorCurrentLimit =
                SpindexerConstants.FEEDER_STATOR_CURRENT_LIMIT;
        leftFeederConfig.CurrentLimits.StatorCurrentLimitEnable = true;
        leftFeederConfig.Feedback.SensorToMechanismRatio = SpindexerConstants.FEEDER_GEAR_RATIO;

        // Left Feeder PID (Slot 0)
        leftFeederConfig.Slot0.kS = SpindexerConstants.LEFT_FEEDER_KS.get();
        leftFeederConfig.Slot0.kV =
                SpindexerConstants.LEFT_FEEDER_KV.get() * SpindexerConstants.FEEDER_GEAR_RATIO;
        leftFeederConfig.Slot0.kA =
                SpindexerConstants.LEFT_FEEDER_KA.get() * SpindexerConstants.FEEDER_GEAR_RATIO;
        leftFeederConfig.Slot0.kP =
                SpindexerConstants.LEFT_FEEDER_KP.get() * SpindexerConstants.FEEDER_GEAR_RATIO;
        leftFeederConfig.Slot0.kI =
                SpindexerConstants.LEFT_FEEDER_KI.get() * SpindexerConstants.FEEDER_GEAR_RATIO;
        leftFeederConfig.Slot0.kD =
                SpindexerConstants.LEFT_FEEDER_KD.get() * SpindexerConstants.FEEDER_GEAR_RATIO;

        leftFeederMotor.getConfigurator().apply(leftFeederConfig);

        // Configure right feeder motor (mirrored)
        var rightFeederConfig = new TalonFXConfiguration();
        rightFeederConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        rightFeederConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
        rightFeederConfig.CurrentLimits.StatorCurrentLimit =
                SpindexerConstants.FEEDER_STATOR_CURRENT_LIMIT;
        rightFeederConfig.CurrentLimits.StatorCurrentLimitEnable = true;
        rightFeederConfig.Feedback.SensorToMechanismRatio = SpindexerConstants.FEEDER_GEAR_RATIO;

        // Right Feeder PID (Slot 0)
        rightFeederConfig.Slot0.kS = SpindexerConstants.RIGHT_FEEDER_KS.get();
        rightFeederConfig.Slot0.kV =
                SpindexerConstants.RIGHT_FEEDER_KV.get() * SpindexerConstants.FEEDER_GEAR_RATIO;
        rightFeederConfig.Slot0.kA =
                SpindexerConstants.RIGHT_FEEDER_KA.get() * SpindexerConstants.FEEDER_GEAR_RATIO;
        rightFeederConfig.Slot0.kP =
                SpindexerConstants.RIGHT_FEEDER_KP.get() * SpindexerConstants.FEEDER_GEAR_RATIO;
        rightFeederConfig.Slot0.kI =
                SpindexerConstants.RIGHT_FEEDER_KI.get() * SpindexerConstants.FEEDER_GEAR_RATIO;
        rightFeederConfig.Slot0.kD =
                SpindexerConstants.RIGHT_FEEDER_KD.get() * SpindexerConstants.FEEDER_GEAR_RATIO;

        rightFeederMotor.getConfigurator().apply(rightFeederConfig);

        // Create status signals - Spindexer
        spindexerVelocity = spindexerMotor.getVelocity();
        spindexerAppliedVolts = spindexerMotor.getMotorVoltage();
        spindexerCurrent = spindexerMotor.getStatorCurrent();

        // Create status signals - Left Feeder
        leftFeederVelocity = leftFeederMotor.getVelocity();
        leftFeederAppliedVolts = leftFeederMotor.getMotorVoltage();
        leftFeederCurrent = leftFeederMotor.getStatorCurrent();

        // Create status signals - Right Feeder
        rightFeederVelocity = rightFeederMotor.getVelocity();
        rightFeederAppliedVolts = rightFeederMotor.getMotorVoltage();
        rightFeederCurrent = rightFeederMotor.getStatorCurrent();

        // Configure update frequencies
        BaseStatusSignal.setUpdateFrequencyForAll(
                SpindexerConstants.STATUS_SIGNAL_UPDATE_FREQUENCY,
                spindexerVelocity,
                spindexerAppliedVolts,
                spindexerCurrent,
                leftFeederVelocity,
                leftFeederAppliedVolts,
                leftFeederCurrent,
                rightFeederVelocity,
                rightFeederAppliedVolts,
                rightFeederCurrent);

        spindexerMotor.optimizeBusUtilization();
        leftFeederMotor.optimizeBusUtilization();
        rightFeederMotor.optimizeBusUtilization();
    }

    @Override
    public void updateInputs(SpindexerIOInputs inputs) {
        BaseStatusSignal.refreshAll(
                spindexerVelocity,
                spindexerAppliedVolts,
                spindexerCurrent,
                leftFeederVelocity,
                leftFeederAppliedVolts,
                leftFeederCurrent,
                rightFeederVelocity,
                rightFeederAppliedVolts,
                rightFeederCurrent);

        // Spindexer inputs
        inputs.spindexerVelocity = Units.rotationsToRadians(spindexerVelocity.getValueAsDouble());
        inputs.spindexerVoltage = spindexerAppliedVolts.getValueAsDouble();
        inputs.spindexerCurrent = spindexerCurrent.getValueAsDouble();
        inputs.spindexerVelocitySetpoint = spindexerVelocitySetpoint;

        // Left feeder inputs
        inputs.leftFeederVelocity = Units.rotationsToRadians(leftFeederVelocity.getValueAsDouble());
        inputs.leftFeederVoltage = leftFeederAppliedVolts.getValueAsDouble();
        inputs.leftFeederCurrent = leftFeederCurrent.getValueAsDouble();
        inputs.leftFeederVelocitySetpoint = leftFeederVelocitySetpoint;

        // Right feeder inputs
        inputs.rightFeederVelocity =
                Units.rotationsToRadians(rightFeederVelocity.getValueAsDouble());
        inputs.rightFeederVoltage = rightFeederAppliedVolts.getValueAsDouble();
        inputs.rightFeederCurrent = rightFeederCurrent.getValueAsDouble();
        inputs.rightFeederVelocitySetpoint = rightFeederVelocitySetpoint;
    }

    @Override
    public void setSpindexerVelocity(double velocityRadPerSec) {
        spindexerVelocitySetpoint = velocityRadPerSec;
        double mechanismRotationsPerSec = Units.radiansToRotations(velocityRadPerSec);
        spindexerMotor.setControl(spindexerVelocityRequest.withVelocity(mechanismRotationsPerSec));
    }

    @Override
    public void setLeftFeederVelocity(double velocityRadPerSec) {
        leftFeederVelocitySetpoint = velocityRadPerSec;
        double mechanismRotationsPerSec = Units.radiansToRotations(velocityRadPerSec);
        leftFeederMotor.setControl(
                leftFeederVelocityRequest.withVelocity(mechanismRotationsPerSec));
    }

    @Override
    public void setRightFeederVelocity(double velocityRadPerSec) {
        rightFeederVelocitySetpoint = velocityRadPerSec;
        double mechanismRotationsPerSec = Units.radiansToRotations(velocityRadPerSec);
        rightFeederMotor.setControl(
                rightFeederVelocityRequest.withVelocity(mechanismRotationsPerSec));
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
        spindexerMotor.stopMotor();
        leftFeederMotor.stopMotor();
        rightFeederMotor.stopMotor();
    }

    @Override
    public void updateSpindexerConfig() {
        var slot0 = new Slot0Configs();
        slot0.kS = SpindexerConstants.SPINDEXER_KS.get();
        slot0.kV = SpindexerConstants.SPINDEXER_KV.get() * SpindexerConstants.SPINDEXER_GEAR_RATIO;
        slot0.kA = SpindexerConstants.SPINDEXER_KA.get() * SpindexerConstants.SPINDEXER_GEAR_RATIO;
        slot0.kP = SpindexerConstants.SPINDEXER_KP.get() * SpindexerConstants.SPINDEXER_GEAR_RATIO;
        slot0.kI = SpindexerConstants.SPINDEXER_KI.get() * SpindexerConstants.SPINDEXER_GEAR_RATIO;
        slot0.kD = SpindexerConstants.SPINDEXER_KD.get() * SpindexerConstants.SPINDEXER_GEAR_RATIO;
        spindexerMotor.getConfigurator().apply(slot0);
    }

    @Override
    public void updateLeftFeederConfig() {
        var slot0 = new Slot0Configs();
        slot0.kS = SpindexerConstants.LEFT_FEEDER_KS.get();
        slot0.kV = SpindexerConstants.LEFT_FEEDER_KV.get() * SpindexerConstants.FEEDER_GEAR_RATIO;
        slot0.kA = SpindexerConstants.LEFT_FEEDER_KA.get() * SpindexerConstants.FEEDER_GEAR_RATIO;
        slot0.kP = SpindexerConstants.LEFT_FEEDER_KP.get() * SpindexerConstants.FEEDER_GEAR_RATIO;
        slot0.kI = SpindexerConstants.LEFT_FEEDER_KI.get() * SpindexerConstants.FEEDER_GEAR_RATIO;
        slot0.kD = SpindexerConstants.LEFT_FEEDER_KD.get() * SpindexerConstants.FEEDER_GEAR_RATIO;
        leftFeederMotor.getConfigurator().apply(slot0);
    }

    @Override
    public void updateRightFeederConfig() {
        var slot0 = new Slot0Configs();
        slot0.kS = SpindexerConstants.RIGHT_FEEDER_KS.get();
        slot0.kV = SpindexerConstants.RIGHT_FEEDER_KV.get() * SpindexerConstants.FEEDER_GEAR_RATIO;
        slot0.kA = SpindexerConstants.RIGHT_FEEDER_KA.get() * SpindexerConstants.FEEDER_GEAR_RATIO;
        slot0.kP = SpindexerConstants.RIGHT_FEEDER_KP.get() * SpindexerConstants.FEEDER_GEAR_RATIO;
        slot0.kI = SpindexerConstants.RIGHT_FEEDER_KI.get() * SpindexerConstants.FEEDER_GEAR_RATIO;
        slot0.kD = SpindexerConstants.RIGHT_FEEDER_KD.get() * SpindexerConstants.FEEDER_GEAR_RATIO;
        rightFeederMotor.getConfigurator().apply(slot0);
    }
}
