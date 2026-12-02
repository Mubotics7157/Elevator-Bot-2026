package frc.robot.subsystems.shooter.flywheel;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.Slot1Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityDutyCycle;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;

/**
 * Phoenix 6 hardware implementation of FlywheelIO. Uses velocity control for shooter flywheel.
 * Supports side-specific PID gains.
 */
public class FlywheelIOReal implements FlywheelIO {

    // Hardware
    private final TalonFX flywheelMotorLeft;
    private final TalonFX flywheelMotorRight;
    private final FlywheelConstants.FlywheelSide side;

    // Control requests
    private final VelocityTorqueCurrentFOC velocityTorqueRequest =
            new VelocityTorqueCurrentFOC(0.0);
    private final VelocityDutyCycle velocityDutyCycleRequest =
            new VelocityDutyCycle(0.0).withSlot(1);
    private final VelocityTorqueCurrentFOC velocityTorqueBangBangRequest =
            new VelocityTorqueCurrentFOC(0.0).withSlot(1);
    private final TorqueCurrentFOC torqueCurrentRequest = new TorqueCurrentFOC(0.0);
    private final VoltageOut voltageRequest = new VoltageOut(0.0);

    // Status signals
    private final StatusSignal<AngularVelocity> velocity;
    private final StatusSignal<Voltage> appliedVolts;
    private final StatusSignal<Current> statorCurrent;
    private final StatusSignal<Temperature> motorTemperature;

    // Setpoint tracking
    private double setpointRPM = 0.0;

    public FlywheelIOReal(FlywheelConstants.FlywheelSide side) {
        this.side = side;
        flywheelMotorRight = new TalonFX(side.motorCanId, FlywheelConstants.CAN_BUS);
        flywheelMotorLeft = new TalonFX(side.leftMotorCanId, FlywheelConstants.CAN_BUS);
        // Configure motor
        var config = new TalonFXConfiguration();

        // Motor output
        config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        config.MotorOutput.Inverted = side.motorInverted;

        // Current limits
        config.CurrentLimits.StatorCurrentLimit = FlywheelConstants.STATOR_CURRENT_LIMIT;
        config.CurrentLimits.StatorCurrentLimitEnable = true;

        // Configure sensor ratio so velocity requests and telemetry are in mechanism rotations/sec.
        config.Feedback.SensorToMechanismRatio = FlywheelConstants.GEAR_RATIO;

        // Torque current limits
        config.TorqueCurrent.PeakForwardTorqueCurrent =
                FlywheelConstants.TORQUE_CURRENT_PEAK_AMPS.get();
        config.TorqueCurrent.PeakReverseTorqueCurrent = 0.0;

        // PID Slot 0 gains from side-specific tunables (for VelocityTorqueCurrentFOC)
        config.Slot0.kS = side.kS.get();
        config.Slot0.kV = side.kV.get() * FlywheelConstants.GEAR_RATIO;
        config.Slot0.kP = side.kP.get() * FlywheelConstants.GEAR_RATIO;
        config.Slot0.kI = side.kI.get() * FlywheelConstants.GEAR_RATIO;
        config.Slot0.kD = side.kD.get() * FlywheelConstants.GEAR_RATIO;

        // PID Slot 1 for bang-bang control (extremely high kP to emulate bang-bang)
        config.Slot1.kP = FlywheelConstants.BANG_BANG_KP.get();

        // Configure duty cycle limits for bang-bang (full forward, no reverse)
        config.MotorOutput.PeakForwardDutyCycle = 1.0;
        config.MotorOutput.PeakReverseDutyCycle = 0.0;

        flywheelMotorRight.getConfigurator().apply(config);
        flywheelMotorLeft.setControl(new Follower(side.motorCanId, MotorAlignmentValue.Opposed));
        // Create status signals
        velocity = flywheelMotorRight.getVelocity();
        appliedVolts = flywheelMotorRight.getMotorVoltage();
        statorCurrent = flywheelMotorRight.getStatorCurrent();
        motorTemperature = flywheelMotorRight.getDeviceTemp();

        // Configure update frequencies
        BaseStatusSignal.setUpdateFrequencyForAll(
                FlywheelConstants.STATUS_SIGNAL_UPDATE_FREQUENCY,
                velocity,
                appliedVolts,
                statorCurrent,
                motorTemperature);

        flywheelMotorRight.optimizeBusUtilization();
        flywheelMotorLeft.optimizeBusUtilization();
    }

    @Override
    public void updateInputs(FlywheelIOInputs inputs) {
        BaseStatusSignal.refreshAll(velocity, appliedVolts, statorCurrent, motorTemperature);

        // Sensor units are mechanism rotations/sec via SensorToMechanismRatio.
        double mechanismRPS = velocity.getValueAsDouble();
        inputs.velocityRPM = mechanismRPS * 60.0;
        inputs.velocityRadPerSec = Units.rotationsToRadians(mechanismRPS);
        inputs.appliedVolts = appliedVolts.getValueAsDouble();
        inputs.statorCurrentAmps = statorCurrent.getValueAsDouble();
        inputs.motorTemperatureCelsius = motorTemperature.getValueAsDouble();
        inputs.setpointRPM = setpointRPM;

        // Check motor connection
        inputs.motorConnected = velocity.getStatus().isOK();
    }

    @Override
    public void runVelocityTorqueCurrentFOC(double velocityRPM) {
        setpointRPM = velocityRPM;
        double mechanismRPS = velocityRPM / 60.0;
        flywheelMotorRight.setControl(velocityTorqueRequest.withVelocity(mechanismRPS));
    }

    @Override
    public void runVelocityDutyCycleBangBang(double velocityRPM) {
        setpointRPM = velocityRPM;
        double mechanismRPS = velocityRPM / 60.0;
        flywheelMotorRight.setControl(velocityDutyCycleRequest.withVelocity(mechanismRPS));
    }

    @Override
    public void runVelocityTorqueCurrentBangBang(double velocityRPM) {
        setpointRPM = velocityRPM;
        double mechanismRPS = velocityRPM / 60.0;
        flywheelMotorRight.setControl(velocityTorqueBangBangRequest.withVelocity(mechanismRPS));
    }

    @Override
    public void runTorqueCurrent(double torqueCurrentAmps) {
        flywheelMotorRight.setControl(
                torqueCurrentRequest.withOutput(
                        MathUtil.clamp(
                                torqueCurrentAmps,
                                0.0,
                                FlywheelConstants.TORQUE_CURRENT_PEAK_AMPS.get())));
    }

    @Override
    public void stop() {
        setpointRPM = 0.0;
        flywheelMotorRight.stopMotor();
    }

    @Override
    public void runVoltage(double volts) {
        flywheelMotorRight.setControl(voltageRequest.withOutput(volts));
    }

    @Override
    public void updatePIDConfig() {
        // Update side-specific PID gains (Slot 0 for VelocityTorqueCurrentFOC)
        var slot0 = new Slot0Configs();
        slot0.kS = side.kS.get();
        slot0.kV = side.kV.get() * FlywheelConstants.GEAR_RATIO;
        slot0.kP = side.kP.get() * FlywheelConstants.GEAR_RATIO;
        slot0.kI = side.kI.get() * FlywheelConstants.GEAR_RATIO;
        slot0.kD = side.kD.get() * FlywheelConstants.GEAR_RATIO;
        flywheelMotorRight.getConfigurator().apply(slot0);

        // Update Slot 1 for bang-bang control
        var slot1 = new Slot1Configs();
        slot1.kP = FlywheelConstants.BANG_BANG_KP.get();
        flywheelMotorRight.getConfigurator().apply(slot1);
    }
}
