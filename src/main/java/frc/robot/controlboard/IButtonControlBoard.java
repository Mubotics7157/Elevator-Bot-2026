package frc.robot.controlboard;

import edu.wpi.first.wpilibj2.command.button.Trigger;

public interface IButtonControlBoard {
    Trigger getWantToXWheels();

    Trigger getWantToAutoAlign();

    Trigger getOffsetFlywheelIncrease();

    Trigger getOffsetFlywheelDecrease();

    Trigger getOffsetHoodIncrease();

    Trigger getOffsetHoodDecrease();
}
