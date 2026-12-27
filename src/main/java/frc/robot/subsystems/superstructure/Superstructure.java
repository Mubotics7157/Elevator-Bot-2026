package frc.robot.subsystems.superstructure;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.Elevator.ElevatorLevel;
import frc.robot.subsystems.elevator.ElevatorConstants;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeConstants;
import org.littletonrobotics.junction.Logger;

/** Coordinates intake and elevator goals across the robot. */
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
    private final Elevator elevator;
    private Goal currentGoal = Goal.IDLE;
    private Goal desiredGoal = Goal.IDLE;
    private Goal goalBeforeOuttake = Goal.DEPLOYED_IDLE;

    public Superstructure(Intake intake, Elevator elevator) {
        this.intake = intake;
        this.elevator = elevator;
    }

    @Override
    public void periodic() {
        boolean goalTransitioning = currentGoal != desiredGoal;
        currentGoal = desiredGoal;

        switch (currentGoal) {
            case IDLE:
                intake.stowArm();
                elevator.setLevel(ElevatorLevel.STOW);
                intake.setRollerVelocity(0);
                break;
            case DEPLOYED_IDLE:
                intake.deployArm();
                elevator.setLevel(ElevatorLevel.STOW);
                intake.setRollerVelocity(0);
                break;
            case INTAKING:
                intake.deployArm();
                elevator.setLevel(ElevatorLevel.STOW);
                intake.setRollerVelocity(
                        SuperstructureConstants.INTAKE_ROLLER_VELOCITY_RAD_PER_SEC);
                break;
            case OUTTAKING:
                intake.deployArm();
                // Keep the elevator at its current level so outtaking works at STOW and L1-L4
                elevator.setLevel(elevator.getTargetLevel());
                intake.setRollerVelocity(
                        -SuperstructureConstants.INTAKE_ROLLER_VELOCITY_RAD_PER_SEC);
                break;
            case SCORE_LEVEL_1:
                intake.deployArm();
                elevator.setLevel(ElevatorLevel.LEVEL_1);
                intake.setRollerVelocity(0);
                break;
            case SCORE_LEVEL_2:
                intake.deployArm();
                elevator.setLevel(ElevatorLevel.LEVEL_2);
                intake.setRollerVelocity(0);
                break;
            case SCORE_LEVEL_3:
                intake.deployArm();
                elevator.setLevel(ElevatorLevel.LEVEL_3);
                intake.setRollerVelocity(0);
                break;
            case SCORE_LEVEL_4:
                intake.deployArm();
                elevator.setLevel(ElevatorLevel.LEVEL_4);
                intake.setRollerVelocity(0);
                break;
        }

        // Log superstructure and mechanism states once per loop
        Logger.recordOutput("Superstructure/CurrentGoal", currentGoal.name());
        Logger.recordOutput("Superstructure/DesiredGoal", desiredGoal.name());
        Logger.recordOutput("Superstructure/AtGoal", atGoal());
        Logger.recordOutput("Superstructure/GoalTransitioning", goalTransitioning);
        Logger.recordOutput("Superstructure/IntakeArmPositionRad", intake.getArmPositionRad());
        Logger.recordOutput(
                "Superstructure/IntakeRollerVelocityRadPerSec",
                intake.getRollerVelocityRadPerSec());
        Logger.recordOutput("Superstructure/ElevatorHeightMeters", elevator.getPositionMeters());
        Logger.recordOutput("Superstructure/ElevatorAtSetpoint", elevator.isAtSetpoint());
    }

    public Goal getCurrentGoal() {
        return currentGoal;
    }

    public Goal getDesiredGoal() {
        return desiredGoal;
    }

    public void setGoal(Goal goal) {
        if (goal == Goal.OUTTAKING && desiredGoal != Goal.OUTTAKING) {
            goalBeforeOuttake =
                    (desiredGoal == Goal.IDLE) ? Goal.DEPLOYED_IDLE : desiredGoal;
        }
        desiredGoal = goal;
    }

    /** Returns to the goal that was active before outtaking (keeping elevator at its level). */
    public void returnFromOuttake() {
        desiredGoal = goalBeforeOuttake;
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
        ElevatorLevel expectedLevel =
                switch (currentGoal) {
                    case IDLE, DEPLOYED_IDLE, INTAKING -> ElevatorLevel.STOW;
                    case OUTTAKING -> elevator.getTargetLevel();
                    case SCORE_LEVEL_1 -> ElevatorLevel.LEVEL_1;
                    case SCORE_LEVEL_2 -> ElevatorLevel.LEVEL_2;
                    case SCORE_LEVEL_3 -> ElevatorLevel.LEVEL_3;
                    case SCORE_LEVEL_4 -> ElevatorLevel.LEVEL_4;
                };
        boolean elevatorAtTarget =
                elevator.isAtHeight(
                        expectedLevel.getHeightMeters(),
                        ElevatorConstants.POSITION_TOLERANCE_METERS);
        return armAtTarget && elevatorAtTarget;
    }

    public Command waitUntilAtGoal() {
        return Commands.waitUntil(this::atGoal).withName("Superstructure Wait At Goal");
    }
}
