package frc.robot.controlboard;

import edu.wpi.first.wpilibj2.command.button.Trigger;

/** Additional driver controls that are independent of robot mechanisms. */
public interface IButtonControlBoard {
    Trigger getWantToXWheels();

}
