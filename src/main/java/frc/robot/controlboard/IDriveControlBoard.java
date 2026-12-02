package frc.robot.controlboard;

import edu.wpi.first.wpilibj2.command.button.Trigger;

public interface IDriveControlBoard {
    double getThrottle();

    double getStrafe();

    double getRotation();

    double getRotationY();

    Trigger resetGyro();

    Trigger getWantHubPathFind();

    Trigger getWantIntake();

    Trigger getWantShoot();

    Trigger getWantFerryShot();

    Trigger getWantFullFieldFerry();

    Trigger getWantManualStowIntake();

    Trigger getWantOuttake();

    Trigger getWantZeroTurrets();

    Trigger getWantForceLowestHood();

    Trigger getWantIntakeWiggle();

    Trigger getWantToggleDumbMode();
}
