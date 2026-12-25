package frc.robot.controlboard;

import edu.wpi.first.wpilibj2.command.button.Trigger;

/** Default operator input facade; replace or extend this class for a different control layout. */
public class ControlBoard implements IDriveControlBoard, IButtonControlBoard {
    private static ControlBoard instance;

    public static ControlBoard getInstance() {
        if (instance == null) {
            instance = new ControlBoard();
        }
        return instance;
    }

    private final IDriveControlBoard driveControls = GamepadDriveControlBoard.getInstance();
    private final IButtonControlBoard buttonControls = GamepadButtonControlBoard.getInstance();

    private ControlBoard() {}

    @Override
    public double getThrottle() {
        return driveControls.getThrottle();
    }

    @Override
    public double getStrafe() {
        return driveControls.getStrafe();
    }

    @Override
    public double getRotation() {
        return driveControls.getRotation();
    }

    @Override
    public Trigger resetGyro() {
        return driveControls.resetGyro();
    }

    @Override
    public Trigger getWantOuttake() {
        return driveControls.getWantOuttake();
    }

    @Override
    public Trigger getWantIntake() {
        return driveControls.getWantIntake();
    }

    @Override
    public Trigger getWantStow() {
        return driveControls.getWantStow();
    }

    @Override
    public Trigger getWantToXWheels() {
        return buttonControls.getWantToXWheels();
    }

    @Override
    public Trigger getWantLevel1() {
        return driveControls.getWantLevel1();
    }

    @Override
    public Trigger getWantLevel2() {
        return driveControls.getWantLevel2();
    }

    @Override
    public Trigger getWantLevel3() {
        return driveControls.getWantLevel3();
    }

    @Override
    public Trigger getWantLevel4() {
        return driveControls.getWantLevel4();
    }
}
