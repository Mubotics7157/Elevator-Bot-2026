package frc.robot.subsystems.superstructure;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeConstants;
import org.littletonrobotics.junction.Logger;

/** Coordinates intake goals. Add other mechanisms here as they become part of this robot. */
public class Superstructure extends SubsystemBase {
    public enum Goal {
        IDLE,
        DEPLOYED_IDLE,
        INTAKING,
        OUTTAKING,
        SCORE_LEVEL_1,
        SCORE_LEVEL_2,
        SCORE_LEVEL_3,
        SCORE_LEVEL_4
    }

    private final Intake intake;
    private final Elevator elevator = new Elevator();
    private Goal currentGoal = Goal.IDLE;
    private Goal desiredGoal = Goal.IDLE;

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

        switch (currentGoal) {
            case IDLE:
                intake.stowArm();
                intake.setRollerVelocity(0);
                break;
            case DEPLOYED_IDLE:
                intake.deployArm();
                intake.setRollerVelocity(0);

                break;
            case INTAKING:
                intake.deployArm();
                intake.setRollerVelocity(
                        SuperstructureConstants.INTAKE_ROLLER_VELOCITY_RAD_PER_SEC);

                break;

            case OUTTAKING:
                intake.deployArm();
                intake.setRollerVelocity(
                        -SuperstructureConstants.INTAKE_ROLLER_VELOCITY_RAD_PER_SEC);
                break;
            case SCORE_LEVEL_1:
                intake.deployArm();
                elevator.moveLevel(1); // TODO: implement when the elevator is added.
                intake.setRollerVelocity(
                        -SuperstructureConstants.INTAKE_ROLLER_VELOCITY_RAD_PER_SEC);
                break;
            case SCORE_LEVEL_2:
                intake.deployArm();
                elevator.moveLevel(2); // TODO: implement when the elevator is added.
                intake.setRollerVelocity(
                        -SuperstructureConstants.INTAKE_ROLLER_VELOCITY_RAD_PER_SEC);
                break;
            case SCORE_LEVEL_3:
                intake.deployArm();
                elevator.moveLevel(3); // TODO: implement when the elevator is added.
                intake.setRollerVelocity(
                        -SuperstructureConstants.INTAKE_ROLLER_VELOCITY_RAD_PER_SEC);
                break;
            case SCORE_LEVEL_4:
                intake.deployArm();
                elevator.moveLevel(4); // TODO: implement when the elevator is added.
                intake.setRollerVelocity(
                        -SuperstructureConstants.INTAKE_ROLLER_VELOCITY_RAD_PER_SEC);
                break;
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
                    case DEPLOYED_IDLE,
                            INTAKING,
                            OUTTAKING,
                            SCORE_LEVEL_1,
                            SCORE_LEVEL_2,
                            SCORE_LEVEL_3,
                            SCORE_LEVEL_4 -> intake.isArmAtPosition(
                            IntakeConstants.ARM_DEPLOYED_POSITION,
                            SuperstructureConstants.ARM_POSITION_TOLERANCE_RAD);
                };
        return armAtTarget;
    }

    public Command waitUntilAtGoal() {
        return Commands.waitUntil(this::atGoal).withName("Superstructure Wait At Goal");
    }
}
