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
        OUTTAKING
        SCORE_LEVEL_1
        SCORE_LEVEL_2
        SCORE_LEVEL_3
        SOCRE_LEVEL_4
    }

    private final Intake intake;


    private Goal currentGoal = Goal.IDLE;
    private Goal desiredGoal = Goal.IDLE;

    // Latch for feeding: once flywheels hit setpoint, stay feeding until we leave SHOOTING
   
    // "Dumb mode": when active and SHOOTING, bypass tolerance/setpoint gating and feed
    // immediately regardless of whether the turrets, hood, and flywheel are at setpoint.
    // Toggled by the driver via the control board; persists across SHOOTING entries until
    // toggled off.

    public Superstructure(Intake intake) {
        this.intake = intake;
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
        currentGoal = desiredGoal;

        // Flywheels only spin in SHOOTING state
        turretManager.setShootingEnabled(currentGoal == Goal.SHOOTING);

        switch (currentGoal) {
            case IDLE:
                intake.stowArm();
                intake.setRollerVelocity(0);
                elevator.moveLevel(1);
                spindexer.stop();
                break;
            case DEPLOYED_IDLE:
                intake.deployArm();
                intake.setRollerVelocity(00);
                elevator.moveLevel(1);
                spindexer.stop();
                break;
            case INTAKING:
                intake.deployArm();
                intake.setRollerVelocity(
                        SuperstructureConstants.INTAKE_ROLLER_VELOCITY_RAD_PER_SEC);
                spindexer.stop();
                break;
            
            case OUTTAKING:
                intake.deployArm();
                intake.setRollerVelocity(
                        -SuperstructureConstants.INTAKE_ROLLER_VELOCITY_RAD_PER_SEC);
                break;
            case SCORE_LEVEL_1:
                intake.deployArm();
                elevator.moveLevel(1);
                //sync to intaking
                break;
            case SCORE_LEVEL_2:
                intake.deployArm();
                elevator.moveLevel(2);
                //sync to intaking
                break;
            case SCORE_LEVEL_3:
                intake.deployArm();
                elevator.moveLevel(3);
                //sync to intaking
                break;
            case SCORE_LEVEL_4:
                intake.deployArm();
                elevator.moveLevel(4);
                //sync to intaking
                break;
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
