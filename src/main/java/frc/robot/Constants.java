package frc.robot;

import edu.wpi.first.math.util.Units;

public class Constants {
    /** Set to true when running without HAL (e.g., unit tests). */
    public static boolean disableHAL = false;

    /** Set by `Main` when running log replay. */
    public static boolean kIsReplay = false;

    /** Enable tuning mode to publish tunables to NetworkTables for live adjustment. */
    public static final boolean tuningMode = false;

    public enum SimControllerType {
        XBOX,
        DUAL_SENSE
    }

    public static final SimControllerType kSimControllerType = SimControllerType.XBOX;

    // Controls
    public static final int kDriveGamepadPort = 0;
    public static final double kSteerJoystickDeadband = 0.05;

    // Simulation
    public static final boolean useMapleSim = true;

    // Example chassis values. Replace with measurements and motor configuration for the new robot.
    public static final double kRobotMassKg = Units.lbsToKilograms(85.5); // kg
    public static final double kRobotMomentOfInertia = 3.868; // kg * m^2
    public static final double kCOGHeightMeters = Units.inchesToMeters(28.482);
    public static final double kBumperLengthInches = 30.75;
    public static final double kBumperWidthInches = 37.75;
    public static final int kDriveMotorCount = 1;

    public static final class AutoConstants {
        // Choreo trajectory following PID gains
        public static final double kPXController = 5.0;
        public static final double kPYController = 5.0;
        public static final double kPThetaController = 5.0;

        // PathPlanner/auto align PID gains
        public static final double kPXYController = 5.0;
        public static final double kPLTEController = 3.0;
        public static final double kPCTEController = 6.0;

        public static final double kMaxEndPathVelocity = 2.0; // m/s
    }
}
