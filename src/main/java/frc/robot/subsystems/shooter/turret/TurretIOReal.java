package frc.robot.subsystems.shooter.turret;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.MotionMagicExpoTorqueCurrentFOC;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.subsystems.shooter.turret.TurretConstants.TurretSide;

/**
 * Phoenix 6 hardware implementation of TurretIO. Uses Motion Magic for smooth position control
 * following Team 254's control parameters. Supports multiple turrets via TurretSide configuration.
 */
public class TurretIOReal implements TurretIO {

    // Hardware
    private final TalonFX turretMotor;
    private final TurretSide side;

    // Control requests
    private final MotionMagicExpoTorqueCurrentFOC positionRequest =
            new MotionMagicExpoTorqueCurrentFOC(0.0);
    private final NeutralOut neutralRequest = new NeutralOut();
    private final DutyCycleOut brakeRequest = new DutyCycleOut(0.0);
    private final VoltageOut voltageRequest = new VoltageOut(0.0);

    // Status signals
    private final StatusSignal<Angle> position;
    private final StatusSignal<AngularVelocity> velocity;
    private final StatusSignal<Voltage> appliedVolts;
    private final StatusSignal<Current> statorCurrent;
    private final StatusSignal<Temperature> motorTemperature;
    private final StatusSignal<Angle> rotorPosition;

    // Setpoint tracking
    private double positionSetpointRad = 0.0;
    private double velocitySetpointRadPerSec = 0.0;

    /**
     * Creates a new TurretIOReal for the specified turret side.
     *
     * @param side The turret side (LEFT or RIGHT) which determines CAN ID and motor inversion
     */
    public TurretIOReal(TurretSide side) {
        this.side = side;
        turretMotor = new TalonFX(side.motorCanId, TurretConstants.CAN_BUS);

        // Configure motor
        var config = new TalonFXConfiguration();

        // Motor output - use side-specific inversion
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        config.MotorOutput.Inverted = side.motorInverted;

        // Current limits (Team 254: 150A stator)
        config.CurrentLimits.StatorCurrentLimit = TurretConstants.STATOR_CURRENT_LIMIT;
        config.CurrentLimits.StatorCurrentLimitEnable = true;

        // Team 254 style: use explicit gearing in code rather than SensorToMechanismRatio.
        // This keeps feedback in raw rotor rotations so PID gains (tuned with ratio=1) work
        // directly.
        // All conversions between mechanism radians and rotor rotations happen in helper methods.
        // See: https://github.com/Team254/FRC-2024-Public
        config.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RotorSensor;
        config.Feedback.RotorToSensorRatio = 1.0;
        config.Feedback.SensorToMechanismRatio = 1.0;

        // Soft limits
        double forwardRotations =
                mechanismRadiansToRotorRotations(TurretConstants.getForwardSoftLimitRad(side));
        double reverseRotations =
                mechanismRadiansToRotorRotations(TurretConstants.getReverseSoftLimitRad(side));
        config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = forwardRotations;
        config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = reverseRotations;
        config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
        config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;

        // Motion Magic Expo configuration (required for MotionMagicExpoTorqueCurrentFOC)
        config.MotionMagic.MotionMagicExpo_kV = TurretConstants.MOTION_MAGIC_EXPO_kV.get();
        config.MotionMagic.MotionMagicExpo_kA = TurretConstants.MOTION_MAGIC_EXPO_kA.get();
        config.MotionMagic.MotionMagicCruiseVelocity =
                TurretConstants.MOTION_MAGIC_CRUISE_VELOCITY.get();

        // PID Slot 0 (from side-specific tunables)
        config.Slot0.kS = side.kS.get();
        config.Slot0.kP = side.kP.get();
        config.Slot0.kI = side.kI.get();
        config.Slot0.kD = side.kD.get();
        config.Slot0.kV = side.kV.get();
        config.Slot0.kA = side.kA.get();

        turretMotor.getConfigurator().apply(config);

        // Create status signals
        position = turretMotor.getPosition();
        velocity = turretMotor.getVelocity();
        appliedVolts = turretMotor.getMotorVoltage();
        statorCurrent = turretMotor.getStatorCurrent();
        motorTemperature = turretMotor.getDeviceTemp();
        rotorPosition = turretMotor.getRotorPosition();

        // Configure update frequencies
        BaseStatusSignal.setUpdateFrequencyForAll(
                TurretConstants.STATUS_SIGNAL_UPDATE_FREQUENCY,
                position,
                velocity,
                appliedVolts,
                statorCurrent,
                motorTemperature,
                rotorPosition);

        turretMotor.optimizeBusUtilization();
    }

    @Override
    public void updateInputs(TurretIOInputs inputs) {
        BaseStatusSignal.refreshAll(
                position, velocity, appliedVolts, statorCurrent, motorTemperature, rotorPosition);

        // Convert raw rotor units into control-frame mechanism angle.
        inputs.positionRad = rotorRotationsToMechanismRadians(position.getValueAsDouble());
        inputs.velocityRadPerSec =
                Units.rotationsToRadians(velocity.getValueAsDouble())
                        / TurretConstants.TURRET_GEAR_RATIO;
        inputs.appliedVolts = appliedVolts.getValueAsDouble();
        inputs.statorCurrentAmps = statorCurrent.getValueAsDouble();
        inputs.motorTemperatureCelsius = motorTemperature.getValueAsDouble();
        inputs.rawRotorRotations = rotorPosition.getValueAsDouble();

        inputs.positionSetpointRad = positionSetpointRad;
        inputs.velocitySetpointRadPerSec = velocitySetpointRadPerSec;

        // Check motor connection (based on signal validity)
        inputs.motorConnected = position.getStatus().isOK();
    }

    @Override
    public void setPosition(
            double positionRad, double velocitySetpointRadPerSec, double feedforwardAmps) {
        positionSetpointRad = positionRad;
        this.velocitySetpointRadPerSec = velocitySetpointRadPerSec;
        double mechanismRotations = mechanismRadiansToRotorRotations(positionRad);
        turretMotor.setControl(
                positionRequest.withPosition(mechanismRotations).withFeedForward(feedforwardAmps));
    }

    @Override
    public void holdPosition(double positionRad) {
        positionSetpointRad = positionRad;
        velocitySetpointRadPerSec = 0.0;
        turretMotor.setControl(brakeRequest.withOutput(0.0));
    }

    @Override
    public void setBrakeMode() {
        turretMotor.setControl(brakeRequest.withOutput(0.0));
    }

    @Override
    public void setCoastMode() {
        turretMotor.setControl(neutralRequest);
    }

    @Override
    public void stop() {
        turretMotor.stopMotor();
    }

    @Override
    public void runVoltage(double volts) {
        turretMotor.setControl(voltageRequest.withOutput(volts));
    }

    @Override
    public void zeroEncoder() {
        turretMotor.setPosition(mechanismRadiansToRotorRotations(0.0));
    }

    @Override
    public void setEncoderPosition(double positionRad) {
        double mechanismRotations = mechanismRadiansToRotorRotations(positionRad);
        turretMotor.setPosition(mechanismRotations);
    }

    /** Get the side this turret IO is configured for. */
    public TurretSide getSide() {
        return side;
    }

    /** Update PID and Motion Magic configuration from LoggableTunable values. */
    public void updateConfig() {
        // Update side-specific PID gains
        var slot0 = new Slot0Configs();
        slot0.kS = side.kS.get();
        slot0.kP = side.kP.get();
        slot0.kI = side.kI.get();
        slot0.kD = side.kD.get();
        slot0.kV = side.kV.get();
        slot0.kA = side.kA.get();
        turretMotor.getConfigurator().apply(slot0);

        // Update Motion Magic Expo parameters
        var motionMagic = new MotionMagicConfigs();
        motionMagic.MotionMagicExpo_kV = TurretConstants.MOTION_MAGIC_EXPO_kV.get();
        motionMagic.MotionMagicExpo_kA = TurretConstants.MOTION_MAGIC_EXPO_kA.get();
        motionMagic.MotionMagicCruiseVelocity = TurretConstants.MOTION_MAGIC_CRUISE_VELOCITY.get();
        turretMotor.getConfigurator().apply(motionMagic);
    }

    /**
     * Converts mechanism radians to rotor rotations for motor commands. Team 254 style: explicit
     * gearing in code, not via SensorToMechanismRatio.
     */
    private double mechanismRadiansToRotorRotations(double mechanismRad) {
        return Units.radiansToRotations(mechanismRad - side.aimZeroOffsetRad)
                * TurretConstants.TURRET_GEAR_RATIO;
    }

    /**
     * Converts rotor rotations to mechanism radians for position feedback. Team 254 style: explicit
     * gearing in code, not via SensorToMechanismRatio.
     */
    private double rotorRotationsToMechanismRadians(double rotorRotations) {
        return Units.rotationsToRadians(rotorRotations / TurretConstants.TURRET_GEAR_RATIO)
                + side.aimZeroOffsetRad;
    }
}
