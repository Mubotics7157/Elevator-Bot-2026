package frc.robot.controlboard;

import edu.wpi.first.wpilibj2.command.button.Trigger;

/** Driver inputs used by the reusable drivetrain controls. */
public interface IDriveControlBoard {
    double getThrottle();

    double getStrafe();

    double getRotation();

    Trigger resetGyro();

    Trigger getWantOuttake();

    Trigger getWantIntake();

    Trigger getWantStow();
}
