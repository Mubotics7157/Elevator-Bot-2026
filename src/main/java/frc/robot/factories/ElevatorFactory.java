package frc.robot.factories;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.elevator.Elevator.ElevatorLevel;
import frc.robot.subsystems.superstructure.Superstructure;
import frc.robot.subsystems.superstructure.Superstructure.Goal;

public final class ElevatorFactory {
    private ElevatorFactory() {}

    /** Creates a one-shot command that selects a superstructure scoring or stow goal. */
    public static Command setScoreLevelCommand(Superstructure superstructure, ElevatorLevel level) {
        Goal goal =
                switch (level) {
                    case STOW -> Goal.IDLE;
                    case LEVEL_1 -> Goal.SCORE_LEVEL_1;
                    case LEVEL_2 -> Goal.SCORE_LEVEL_2;
                    case LEVEL_3 -> Goal.SCORE_LEVEL_3;
                    case LEVEL_4 -> Goal.SCORE_LEVEL_4;
                };

        return superstructure
                .runOnce(() -> superstructure.setGoal(goal))
                .withName("setScoreLevelCommand " + level);
    }

    public static Command manualStowCommand(Superstructure superstructure) {
        return superstructure
                .startEnd(
                        () -> superstructure.setGoal(Goal.IDLE),
                        () -> superstructure.setGoal(Goal.IDLE))
                .withName("manualStowCommand");
    }
}
