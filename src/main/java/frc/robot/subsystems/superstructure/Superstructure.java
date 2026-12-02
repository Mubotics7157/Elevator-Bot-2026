package frc.robot.subsystems.superstructure;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.filter.Debouncer.DebounceType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeConstants;
import frc.robot.subsystems.shooter.TurretManager;
import frc.robot.subsystems.spindexer.Spindexer;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.Logger;

public class Superstructure extends SubsystemBase {

    public enum Goal {
        IDLE,
        DEPLOYED_IDLE, // Arm stays deployed but rollers stopped
        INTAKING,
        SHOOTING,
        OUTTAKING
    }

    private final Intake intake;
    private final Spindexer spindexer;
    private final TurretManager turretManager;

    private Goal currentGoal = Goal.IDLE;
    private Goal desiredGoal = Goal.IDLE;

    // Latch for feeding: once flywheels hit setpoint, stay feeding until we leave SHOOTING
    private boolean feedingLatched = false;
    private final Debouncer flywheelReadyDebouncer =
            new Debouncer(
                    SuperstructureConstants.FLYWHEEL_READY_DEBOUNCE_SEC, DebounceType.kRising);

    // "Dumb mode": when active and SHOOTING, bypass tolerance/setpoint gating and feed
    // immediately regardless of whether the turrets, hood, and flywheel are at setpoint.
    // Toggled by the driver via the control board; persists across SHOOTING entries until
    // toggled off.
    private boolean dumbModeEnabled = false;

    private BooleanSupplier wiggleRequestSupplier = () -> false;
    private double wiggleStartTimeSeconds = 0.0;
    private boolean wasWiggleActive = false;

    public Superstructure(Intake intake, Spindexer spindexer, TurretManager turretManager) {
        this.intake = intake;
        this.spindexer = spindexer;
        this.turretManager = turretManager;
    }

    @Override
    public void periodic() {
        // Log current states
        Logger.recordOutput("Superstructure/CurrentGoal", currentGoal.toString());
        Logger.recordOutput("Superstructure/DesiredGoal", desiredGoal.toString());
        Logger.recordOutput("Superstructure/AtGoal", atGoal());
        Logger.recordOutput("Superstructure/GoalTransitioning", currentGoal != desiredGoal);

        // Log intake state from superstructure perspective
        Logger.recordOutput("Superstructure/IntakeArmPositionRad", intake.getArmPositionRad());
        Logger.recordOutput(
                "Superstructure/IntakeRollerVelocityRadPerSec",
                intake.getRollerVelocityRadPerSec());

        // Log spindexer state from superstructure perspective
        Logger.recordOutput(
                "Superstructure/SpindexerVelocityRadPerSec",
                spindexer.getSpindexerVelocityRadPerSec());
        Logger.recordOutput(
                "Superstructure/LeftFeederVelocityRadPerSec",
                spindexer.getLeftFeederVelocityRadPerSec());
        Logger.recordOutput(
                "Superstructure/RightFeederVelocityRadPerSec",
                spindexer.getRightFeederVelocityRadPerSec());
        Logger.recordOutput("Superstructure/SpindexerRunning", spindexer.isRunning());
        Logger.recordOutput("Superstructure/FeedingLatched", feedingLatched);
        Logger.recordOutput("Superstructure/DumbModeEnabled", dumbModeEnabled);

        // Reset feeding latch and debouncer when entering or leaving SHOOTING state
        if (currentGoal != desiredGoal
                && (currentGoal == Goal.SHOOTING || desiredGoal == Goal.SHOOTING)) {
            feedingLatched = false;
            flywheelReadyDebouncer.calculate(false);
        }

        currentGoal = desiredGoal;

        // Flywheels only spin in SHOOTING state
        turretManager.setShootingEnabled(currentGoal == Goal.SHOOTING);

        switch (currentGoal) {
            case IDLE:
                intake.stowArm();
                intake.setRollerVelocity(0);
                spindexer.stop();
                break;
            case DEPLOYED_IDLE:
                intake.deployArm();
                intake.setRollerVelocity(00);
                spindexer.stop();
                break;
            case INTAKING:
                intake.deployArm();
                intake.setRollerVelocity(
                        SuperstructureConstants.INTAKE_ROLLER_VELOCITY_RAD_PER_SEC);
                spindexer.stop();
                break;
            case SHOOTING:
                // Flywheels are enabled above. Latch feeding once flywheels hit setpoint
                // (debounced). Once latched, feeders stay running even if RPM dips below
                // tolerance. Latch resets when we leave SHOOTING state.
                //
                // Dumb mode short-circuits the gate entirely: feeders run immediately on
                // entry to SHOOTING regardless of tolerances. The latch keeps updating in
                // the background so behavior reverts cleanly if dumb mode is toggled off
                // mid-shot.
                if (flywheelReadyDebouncer.calculate(turretManager.isReadyToShoot())) {
                    feedingLatched = true;
                }
                boolean shouldFeed = feedingLatched || dumbModeEnabled;
                if (shouldFeed) {
                    spindexer.setSpindexerVelocity(
                            SuperstructureConstants.SPINDEXER_VELOCITY_RAD_PER_SEC);
                    spindexer.setRightFeederVelocity(
                            SuperstructureConstants.FEEDER_VELOCITY_RAD_PER_SEC);
                    spindexer.setLeftFeederVelocity(
                            SuperstructureConstants.LEFT_FEEDER_FLYWHEEL_VELOCITY);
                } else {
                    spindexer.stop();
                }

                // Wiggle the intake arm while the driver holds the wiggle button during
                // shooting. Motion is bounded between the deployed and wiggle positions.
                // During autonomous, wiggle is always active while shooting so every ball
                // makes it through the shooter without driver input.
                boolean wiggleRequested =
                        wiggleRequestSupplier.getAsBoolean() || DriverStation.isAutonomous();
                boolean wiggleActive =
                        wiggleRequested && SuperstructureConstants.WIGGLE_ENABLED.get() > 0.5;
                Logger.recordOutput("Superstructure/WiggleActive", wiggleActive);
                Logger.recordOutput("Superstructure/WiggleRequested", wiggleRequested);
                if (wiggleActive) {
                    if (!wasWiggleActive) {
                        wiggleStartTimeSeconds = Timer.getFPGATimestamp();
                    }

                    double elapsedTime = Timer.getFPGATimestamp() - wiggleStartTimeSeconds;
                    double frequency = SuperstructureConstants.WIGGLE_FREQUENCY_HZ.get();
                    double halfPeriod = 1.0 / (2.0 * frequency);
                    double phase = (elapsedTime % (2.0 * halfPeriod)) / halfPeriod;
                    double progress = phase < 1.0 ? phase : 2.0 - phase;
                    double armPosition =
                            IntakeConstants.ARM_DEPLOYED_POSITION
                                    + progress
                                            * (IntakeConstants.ARM_WIGGLE_POSITION
                                                    - IntakeConstants.ARM_DEPLOYED_POSITION);
                    Logger.recordOutput("Superstructure/WiggleProgress", progress);
                    Logger.recordOutput("Superstructure/ShootingArmTarget", armPosition);
                    intake.setArmPosition(armPosition);
                } else {
                    Logger.recordOutput("Superstructure/WiggleProgress", 0.0);
                    Logger.recordOutput(
                            "Superstructure/ShootingArmTarget",
                            IntakeConstants.ARM_DEPLOYED_POSITION);
                    intake.deployArm();
                }
                wasWiggleActive = wiggleActive;
                intake.setRollerVelocity(
                        SuperstructureConstants.INTAKE_ROLLER_VELOCITY_RAD_PER_SEC);
                break;
            case OUTTAKING:
                intake.deployArm();
                intake.setRollerVelocity(
                        -SuperstructureConstants.INTAKE_ROLLER_VELOCITY_RAD_PER_SEC);
                spindexer.setSpindexerVelocity(
                        -SuperstructureConstants.SPINDEXER_VELOCITY_RAD_PER_SEC);
                break;
        }

        if (currentGoal != Goal.SHOOTING) {
            Logger.recordOutput("Superstructure/WiggleRequested", false);
            Logger.recordOutput("Superstructure/WiggleActive", false);
            Logger.recordOutput("Superstructure/WiggleProgress", 0.0);
            Logger.recordOutput(
                    "Superstructure/ShootingArmTarget", IntakeConstants.ARM_DEPLOYED_POSITION);
            wasWiggleActive = false;
        }
    }

    public Goal getCurrentGoal() {
        return currentGoal;
    }

    public Goal getDesiredGoal() {
        return desiredGoal;
    }

    public void setGoal(Goal goal) {
        desiredGoal = goal;
    }

    public void setWiggleRequestSupplier(BooleanSupplier wiggleRequestSupplier) {
        this.wiggleRequestSupplier = wiggleRequestSupplier;
    }

    /**
     * Driver "dumb mode" — when enabled, the SHOOTING state bypasses tolerance/setpoint gating and
     * feeds balls immediately on entry, regardless of whether the turrets, hood, and flywheel have
     * reached their setpoints. Toggled by the driver via the control board.
     *
     * @return True if dumb mode is currently active.
     */
    public boolean isDumbModeEnabled() {
        return dumbModeEnabled;
    }

    /** Set dumb mode explicitly. See {@link #isDumbModeEnabled()}. */
    public void setDumbModeEnabled(boolean enabled) {
        dumbModeEnabled = enabled;
    }

    /** Toggle dumb mode on/off. Intended for an .onTrue() driver button binding. */
    public void toggleDumbMode() {
        dumbModeEnabled = !dumbModeEnabled;
    }

    public boolean atGoal() {
        if (currentGoal != desiredGoal) {
            return false;
        }

        return switch (currentGoal) {
            case IDLE -> intake.isArmAtPosition(
                    IntakeConstants.ARM_STOWED_POSITION,
                    SuperstructureConstants.ARM_POSITION_TOLERANCE_RAD);
            case DEPLOYED_IDLE, INTAKING, OUTTAKING -> intake.isArmAtPosition(
                    IntakeConstants.ARM_DEPLOYED_POSITION,
                    SuperstructureConstants.ARM_POSITION_TOLERANCE_RAD);
            case SHOOTING -> spindexer.isRunning();
        };
    }

    /**
     * Command to wait until the superstructure reaches its current goal.
     *
     * @return Command that completes when atGoal() returns true
     */
    public Command waitUntilAtGoal() {
        return Commands.waitUntil(this::atGoal).withName("Superstructure Wait At Goal");
    }
}
