package frc.robot.subsystems.drive;

import edu.wpi.first.wpilibj.RobotBase;
import frc.robot.Constants;

public class DriveConstants {
    public static final double kWheelCoefficientOfFriction = 2.255;
    public static final double kDriveMaxSpeed = 5.85;
    public static final double kMaxAccelerationMetersPerSecondSquared = 10.0;
    public static final double kMaxXAccelerationMetersPerSecondSquared = 10.0;
    public static final double kMaxYAccelerationMetersPerSecondSquared = 10.0;
    public static final double kDriveMaxAngularRate = 16.475;
    public static final double kMaxAngularSpeedRadiansPerSecondSquared = 20.0;

    public static final double kHeadingControllerP = 5.0;
    public static final double kHeadingControllerI = 0.0;
    public static final double kHeadingControllerD = 0.0;

    public static final CommandSwerveDrivetrain kDrivetrain =
            RobotBase.isSimulation()
                    ? CompTunerConstants.createDrivetrain()
                    : (Constants.kIsPracticeBot
                            ? PracTunerConstants.createDrivetrain()
                            : CompTunerConstants.createDrivetrain());

    // Odometry/vision standard deviations
    public static final double kDisabledDriveXStdDev = 1.0;
    public static final double kDisabledDriveYStdDev = 1.0;
    public static final double kDisabledDriveRotStdDev = 1.0;

    public static final double kEnabledDriveXStdDev = 0.3;
    public static final double kEnabledDriveYStdDev = 0.3;
    public static final double kEnabledDriveRotStdDev = 0.2;
}
