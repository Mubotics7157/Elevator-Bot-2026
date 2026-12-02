package frc.robot.controlboard;

import edu.wpi.first.wpilibj2.command.button.Trigger;

public class ControlBoard implements IDriveControlBoard, IButtonControlBoard {
    private static ControlBoard instance = null;

    public static ControlBoard getInstance() {
        if (instance == null) {
            instance = new ControlBoard();
        }
        return instance;
    }

    private final IDriveControlBoard driveControlBoard;
    private final IButtonControlBoard buttonControlBoard;

    private ControlBoard() {
        driveControlBoard = GamepadDriveControlBoard.getInstance();
        buttonControlBoard = GamepadButtonControlBoard.getInstance();
    }

    @Override
    public double getThrottle() {
        return driveControlBoard.getThrottle();
    }

    @Override
    public double getStrafe() {
        return driveControlBoard.getStrafe();
    }

    @Override
    public double getRotation() {
        return driveControlBoard.getRotation();
    }

    @Override
    public double getRotationY() {
        return driveControlBoard.getRotationY();
    }

    @Override
    public Trigger resetGyro() {
        return driveControlBoard.resetGyro();
    }

    @Override
    public Trigger getWantToXWheels() {
        return buttonControlBoard.getWantToXWheels();
    }

    @Override
    public Trigger getWantToAutoAlign() {
        return buttonControlBoard.getWantToAutoAlign();
    }

    @Override
    public Trigger getWantHubPathFind() {
        return driveControlBoard.getWantHubPathFind();
    }

    @Override
    public Trigger getWantIntake() {
        return driveControlBoard.getWantIntake();
    }

    @Override
    public Trigger getWantShoot() {
        return driveControlBoard.getWantShoot();
    }

    @Override
    public Trigger getWantManualStowIntake() {
        return driveControlBoard.getWantManualStowIntake();
    }

    @Override
    public Trigger getWantOuttake() {
        return driveControlBoard.getWantOuttake();
    }

    @Override
    public Trigger getWantFerryShot() {
        return driveControlBoard.getWantFerryShot();
    }

    @Override
    public Trigger getWantFullFieldFerry() {
        return driveControlBoard.getWantFullFieldFerry();
    }

    @Override
    public Trigger getWantForceLowestHood() {
        return driveControlBoard.getWantForceLowestHood();
    }

    @Override
    public Trigger getOffsetFlywheelIncrease() {
        return buttonControlBoard.getOffsetFlywheelIncrease();
    }

    @Override
    public Trigger getOffsetFlywheelDecrease() {
        return buttonControlBoard.getOffsetFlywheelDecrease();
    }

    @Override
    public Trigger getOffsetHoodIncrease() {
        return buttonControlBoard.getOffsetHoodIncrease();
    }

    @Override
    public Trigger getOffsetHoodDecrease() {
        return buttonControlBoard.getOffsetHoodDecrease();
    }

    @Override
    public Trigger getWantZeroTurrets() {
        return driveControlBoard.getWantZeroTurrets();
    }

    @Override
    public Trigger getWantIntakeWiggle() {
        return driveControlBoard.getWantIntakeWiggle();
    }

    @Override
    public Trigger getWantToggleDumbMode() {
        return driveControlBoard.getWantToggleDumbMode();
    }
}
