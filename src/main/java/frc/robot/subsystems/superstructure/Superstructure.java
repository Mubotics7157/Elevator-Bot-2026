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

    public Superstructure(Intake intake, Elevator elevator) {
        this.intake = intake;
        this.elevator = elevator;
    }

    @Override
    public void periodic() {
        // Log current states
        Logger.recordOutput("Superstructure/CurrentGoal", currentGoal.toString());
        Logger.recordOutput("Superstructure/DesiredGoal", desiredGoal.toString());
        Logger.recordOutput("Superstructure/AtGoal", atGoal());
        Logger.recordOutput("Superstructure/GoalTransitioning", currentGoal != desiredGoal);
        // Log mechanism states from superstructure perspective
        Logger.recordOutput("Superstructure/IntakeArmPositionRad", intake.getArmPositionRad());
        Logger.recordOutput(
                "Superstructure/IntakeRollerVelocityRadPerSec",
                intake.getRollerVelocityRadPerSec());
        Logger.recordOutput("Superstructure/ElevatorHeightMeters", elevator.getPositionMeters());
        Logger.recordOutput("Superstructure/ElevatorAtSetpoint", elevator.isAtSetpoint());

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
                elevator.setLevel(ElevatorLevel.STOW);
                intake.setRollerVelocity(
                        -SuperstructureConstants.INTAKE_ROLLER_VELOCITY_RAD_PER_SEC);
                break;
            case SCORE_LEVEL_1:
                intake.deployArm();
                elevator.setLevel(ElevatorLevel.LEVEL_1);

                if (atGoal()) {
                    intake.setRollerVelocity(
                            -SuperstructureConstants.INTAKE_ROLLER_VELOCITY_RAD_PER_SEC);
                } else {
                    intake.setRollerVelocity(0);
                }
                break;
            case SCORE_LEVEL_2:
                intake.deployArm();
                elevator.setLevel(ElevatorLevel.LEVEL_2);

                if (atGoal()) {
                    intake.setRollerVelocity(
                            -SuperstructureConstants.INTAKE_ROLLER_VELOCITY_RAD_PER_SEC);
                } else {
                    intake.setRollerVelocity(0);
                }
                break;
            case SCORE_LEVEL_3:
                intake.deployArm();
                elevator.setLevel(ElevatorLevel.LEVEL_3);

                if (atGoal()) {
                    intake.setRollerVelocity(
                            -SuperstructureConstants.INTAKE_ROLLER_VELOCITY_RAD_PER_SEC);
                } else {
                    intake.setRollerVelocity(0);
                }
                break;
            case SCORE_LEVEL_4:
                intake.deployArm();
                elevator.setLevel(ElevatorLevel.LEVEL_4);

                if (atGoal()) {
                    intake.setRollerVelocity(
                            -SuperstructureConstants.INTAKE_ROLLER_VELOCITY_RAD_PER_SEC);
                } else {
                    intake.setRollerVelocity(0);
                }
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
        ElevatorLevel expectedLevel =
                switch (currentGoal) {
                    case IDLE, DEPLOYED_IDLE, INTAKING, OUTTAKING -> ElevatorLevel.STOW;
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
