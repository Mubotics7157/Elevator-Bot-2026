package frc.robot.controlboard;

import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Constants;
import frc.robot.Robot;
import frc.robot.lib.util.CommandSimXboxController;

/** Secondary, mechanism-independent driver controls. */
public class GamepadButtonControlBoard implements IButtonControlBoard {
    private static GamepadButtonControlBoard instance;

    public static GamepadButtonControlBoard getInstance() {
        if (instance == null) {
            instance = new GamepadButtonControlBoard();
        }
        return instance;
    }

    private final CommandXboxController controller;

    private GamepadButtonControlBoard() {
        if (Robot.isSimulation()) {
            controller = new CommandSimXboxController(Constants.kDriveGamepadPort);
        } else {
            controller = new CommandXboxController(Constants.kDriveGamepadPort);
        }
    }

    @Override
    public Trigger getWantToXWheels() {
        return controller.start().and(controller.back().negate());
    }

}
