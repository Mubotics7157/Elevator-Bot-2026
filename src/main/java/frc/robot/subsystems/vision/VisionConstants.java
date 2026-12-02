package frc.robot.subsystems.vision;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;

public class VisionConstants {
    public static final double kLargeVariance = 1e6;

    public static final int kMegatag1XStdDevIndex = 0;
    public static final int kMegatag1YStdDevIndex = 1;
    public static final int kMegatag1YawStdDevIndex = 5;

    public static final int kExpectedStdDevArrayLength = 12;

    // Replace these example camera names and zero transforms with measurements from the new robot.
    // Camera A
    public static final double kCameraAPitchDegrees = 0.0;
    public static final double kCameraAPitchRads = Units.degreesToRadians(kCameraAPitchDegrees);
    public static final double kCameraAHeightOffGroundMeters = 0.0;
    public static final String kLimelightATableName = "limelight-camera-a";
    public static final double kRobotToCameraAForward = 0.0;
    public static final double kRobotToCameraASide = 0.0;
    public static final Rotation2d kCameraAYawOffset = Rotation2d.fromDegrees(0.0);
    public static final double kCameraARollOffsetDegrees = 0.0;
    public static final Transform2d kRobotToCameraA =
            new Transform2d(
                    new Translation2d(kRobotToCameraAForward, kRobotToCameraASide),
                    kCameraAYawOffset);
    public static final Transform3d kRobotToCameraA3d =
            new Transform3d(
                    new Translation3d(
                            kRobotToCameraAForward,
                            kRobotToCameraASide,
                            kCameraAHeightOffGroundMeters),
                    new Rotation3d(
                            kCameraARollOffsetDegrees,
                            -kCameraAPitchRads,
                            kCameraAYawOffset.getRadians()));

    // Camera B
    public static final double kCameraBPitchDegrees = 0.0;
    public static final double kCameraBPitchRads = Units.degreesToRadians(kCameraBPitchDegrees);
    public static final double kCameraBHeightOffGroundMeters = 0.0;
    public static final String kLimelightBTableName = "limelight-camera-b";
    public static final double kRobotToCameraBForward = 0.0;
    public static final double kRobotToCameraBSide = 0.0;
    public static final Rotation2d kCameraBYawOffset = Rotation2d.fromDegrees(0.0);
    public static final double kCameraBRollOffsetDegrees = 0.0;
    public static final Transform2d kRobotToCameraB =
            new Transform2d(
                    new Translation2d(kRobotToCameraBForward, kRobotToCameraBSide),
                    kCameraBYawOffset);
    public static final Transform3d kRobotToCameraB3d =
            new Transform3d(
                    new Translation3d(
                            kRobotToCameraBForward,
                            kRobotToCameraBSide,
                            kCameraBHeightOffGroundMeters),
                    new Rotation3d(
                            kCameraBRollOffsetDegrees,
                            -kCameraBPitchRads,
                            kCameraBYawOffset.getRadians()));

    // Vision processing thresholds
    public static final double kDefaultAmbiguityThreshold = 0.3;
    public static final double kDefaultYawDiffThreshold = 5.0;
    public static final double kTagAreaThresholdForYawCheck = 2.0;
    public static final double kTagMinAreaForSingleTagMegatag = 1.0;
    public static final double kDefaultZThreshold = 0.75;
    public static final double kDefaultNormThreshold = 1.0;
}
