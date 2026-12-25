package frc.robot.controlboard;

import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Constants;
import frc.robot.Robot;
import frc.robot.lib.util.CommandSimXboxController;

/** Xbox controller mapping for the default driver controls. */
public class GamepadDriveControlBoard implements IDriveControlBoard {
    private static GamepadDriveControlBoard instance;

    public static GamepadDriveControlBoard getInstance() {
        if (instance == null) {
            instance = new GamepadDriveControlBoard();
        }
        return instance;
    }

    private final CommandXboxController controller;

    private GamepadDriveControlBoard() {
        if (Robot.isSimulation()) {
            controller = new CommandSimXboxController(Constants.kDriveGamepadPort);
        } else {
            controller = new CommandXboxController(Constants.kDriveGamepadPort);
        }
    }

    @Override
    public double getThrottle() {
        return -Math.pow(Math.abs(controller.getLeftY()), 1.5) * Math.signum(controller.getLeftY());
    }

    @Override
    public double getStrafe() {
        return -Math.pow(Math.abs(controller.getLeftX()), 1.5) * Math.signum(controller.getLeftX());
    }

    @Override
    public double getRotation() {
        return -Math.pow(Math.abs(controller.getRightX()), 2.0)
                * Math.signum(controller.getRightX());
    }

    @Override
    public Trigger resetGyro() {
        return controller.x().and(controller.start().negate());
    }

    @Override
    public Trigger getWantOuttake() {
        return controller.rightBumper();
    }

    @Override
    public Trigger getWantIntake() {
        return controller.leftBumper();
    }

    @Override
    public Trigger getWantStow() {
        return controller.b();
    }

    @Override
    public Trigger getWantLevel1() {
        return controller.povDown();
    }

    @Override
    public Trigger getWantLevel2() {
        return controller.povLeft();
    }

    @Override
    public Trigger getWantLevel3() {
        return controller.povRight();
    }

    @Override
    public Trigger getWantLevel4() {
        return controller.povUp();
    }
}
