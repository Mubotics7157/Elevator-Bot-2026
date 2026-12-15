package frc.robot.subsystems.superstructure;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeConstants;
import org.littletonrobotics.junction.Logger;

/** Coordinates intake goals. Add other mechanisms here as they become part of this robot. */
public class Superstructure extends SubsystemBase {
    public enum Goal {
        IDLE,
        DEPLOYED_IDLE,
        INTAKING,
        OUTTAKING
    }

    private final Intake intake;
    private Goal currentGoal = Goal.IDLE;
    private Goal desiredGoal = Goal.IDLE;

    public Superstructure(Intake intake) {
        this.intake = intake;
    }

    @Override
    public void periodic() {
        currentGoal = desiredGoal;
        switch (currentGoal) {
            case IDLE -> {
                intake.stowArm();
                intake.stopRoller();
            }
            case DEPLOYED_IDLE -> {
                intake.deployArm();
                intake.stopRoller();
            }
            case INTAKING -> {
                intake.deployArm();
                intake.setRollerVelocity(
                        SuperstructureConstants.INTAKE_ROLLER_VELOCITY_RAD_PER_SEC);
            }
            case OUTTAKING -> {
                intake.deployArm();
                intake.setRollerVelocity(
                        -SuperstructureConstants.INTAKE_ROLLER_VELOCITY_RAD_PER_SEC);
            }
        }

        Logger.recordOutput("Superstructure/CurrentGoal", currentGoal.name());
        Logger.recordOutput("Superstructure/DesiredGoal", desiredGoal.name());
        Logger.recordOutput("Superstructure/AtGoal", atGoal());
        Logger.recordOutput("Superstructure/GoalTransitioning", currentGoal != desiredGoal);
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

    public Command goToGoal(Goal goal) {
        return Commands.runOnce(() -> setGoal(goal), this).withName("Superstructure: " + goal);
    }

    public boolean atGoal() {
        if (currentGoal != desiredGoal) {
            return false;
        }
        boolean armAtTarget =
                switch (currentGoal) {
                    case IDLE -> intake.isArmAtPosition(
                            IntakeConstants.ARM_STOWED_POSITION,
                            SuperstructureConstants.ARM_POSITION_TOLERANCE_RAD);
                    case DEPLOYED_IDLE, INTAKING, OUTTAKING -> intake.isArmAtPosition(
                            IntakeConstants.ARM_DEPLOYED_POSITION,
                            SuperstructureConstants.ARM_POSITION_TOLERANCE_RAD);
                };
        return armAtTarget;
    }

    public Command waitUntilAtGoal() {
        return Commands.waitUntil(this::atGoal).withName("Superstructure Wait At Goal");
    }
}
