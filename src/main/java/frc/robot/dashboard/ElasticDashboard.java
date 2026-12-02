package frc.robot.dashboard;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.networktables.GenericEntry;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.shuffleboard.BuiltInLayouts;
import edu.wpi.first.wpilibj.shuffleboard.BuiltInWidgets;
import edu.wpi.first.wpilibj.shuffleboard.Shuffleboard;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardLayout;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardTab;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotState;
import frc.robot.util.Elastic;
import frc.robot.util.Elastic.Notification;
import frc.robot.util.Elastic.NotificationLevel;
import java.util.Map;

/** Dashboard integration for robot status, drivetrain telemetry, and vision status. */
public class ElasticDashboard {
    private final RobotState robotState;
    private final Field2d field = new Field2d();

    private final GenericEntry matchTimeEntry;
    private final GenericEntry batteryVoltageEntry;
    private final GenericEntry allianceEntry;
    private final GenericEntry enabledEntry;
    private final GenericEntry modeEntry;
    private final GenericEntry driveXEntry;
    private final GenericEntry driveYEntry;
    private final GenericEntry driveHeadingEntry;
    private final GenericEntry driveSpeedEntry;
    private final GenericEntry visionUsingEntry;
    private final GenericEntry cameraASeesTargetEntry;
    private final GenericEntry cameraBSeesTargetEntry;
    private final GenericEntry totalTagsEntry;

    private final edu.wpi.first.networktables.NetworkTableEntry ntUsingVision;
    private final edu.wpi.first.networktables.NetworkTableEntry ntCameraASeesTarget;
    private final edu.wpi.first.networktables.NetworkTableEntry ntCameraBSeesTarget;
    private final edu.wpi.first.networktables.NetworkTableEntry ntCameraAMegatagCount;
    private final edu.wpi.first.networktables.NetworkTableEntry ntCameraBMegatagCount;

    public ElasticDashboard(RobotState robotState) {
        this.robotState = robotState;

        ShuffleboardTab competitionTab = Shuffleboard.getTab("Competition");
        ShuffleboardLayout matchStatus =
                competitionTab
                        .getLayout("Match Status", BuiltInLayouts.kList)
                        .withSize(2, 4)
                        .withPosition(0, 0)
                        .withProperties(Map.of("Label position", "TOP"));
        matchTimeEntry =
                matchStatus
                        .add("Match Time", 0.0)
                        .withWidget(BuiltInWidgets.kNumberBar)
                        .withProperties(Map.of("Min", 0, "Max", 150))
                        .getEntry();
        allianceEntry = matchStatus.add("Alliance", "Unknown").getEntry();
        modeEntry = matchStatus.add("Mode", "Disabled").getEntry();
        enabledEntry =
                matchStatus.add("Enabled", false).withWidget(BuiltInWidgets.kBooleanBox).getEntry();

        ShuffleboardLayout robotStatus =
                competitionTab
                        .getLayout("Robot Status", BuiltInLayouts.kList)
                        .withSize(2, 3)
                        .withPosition(2, 0)
                        .withProperties(Map.of("Label position", "TOP"));
        batteryVoltageEntry =
                robotStatus
                        .add("Battery (V)", 12.0)
                        .withWidget(BuiltInWidgets.kVoltageView)
                        .withProperties(Map.of("Min", 0, "Max", 14))
                        .getEntry();
        competitionTab
                .add("Field", field)
                .withWidget(BuiltInWidgets.kField)
                .withSize(5, 3)
                .withPosition(4, 0);

        ShuffleboardTab driveTab = Shuffleboard.getTab("Drive");
        ShuffleboardLayout poseLayout =
                driveTab.getLayout("Robot Pose", BuiltInLayouts.kList)
                        .withSize(2, 4)
                        .withPosition(0, 0)
                        .withProperties(Map.of("Label position", "TOP"));
        driveXEntry = poseLayout.add("X (m)", 0.0).getEntry();
        driveYEntry = poseLayout.add("Y (m)", 0.0).getEntry();
        driveHeadingEntry = poseLayout.add("Heading (deg)", 0.0).getEntry();
        driveSpeedEntry =
                poseLayout
                        .add("Speed (m/s)", 0.0)
                        .withWidget(BuiltInWidgets.kNumberBar)
                        .withProperties(Map.of("Min", 0, "Max", 5))
                        .getEntry();
        driveTab.add("Field", field)
                .withWidget(BuiltInWidgets.kField)
                .withSize(5, 3)
                .withPosition(2, 0);

        ShuffleboardTab visionTab = Shuffleboard.getTab("Vision");
        ShuffleboardLayout visionStatus =
                visionTab
                        .getLayout("Vision Status", BuiltInLayouts.kList)
                        .withSize(2, 4)
                        .withPosition(0, 0)
                        .withProperties(Map.of("Label position", "TOP"));
        visionUsingEntry =
                visionStatus
                        .add("Using Vision", false)
                        .withWidget(BuiltInWidgets.kBooleanBox)
                        .getEntry();
        ShuffleboardLayout cameraStatus =
                visionTab
                        .getLayout("Camera Status", BuiltInLayouts.kList)
                        .withSize(2, 3)
                        .withPosition(2, 0)
                        .withProperties(Map.of("Label position", "TOP"));
        cameraASeesTargetEntry =
                cameraStatus
                        .add("Camera A Target", false)
                        .withWidget(BuiltInWidgets.kBooleanBox)
                        .getEntry();
        cameraBSeesTargetEntry =
                cameraStatus
                        .add("Camera B Target", false)
                        .withWidget(BuiltInWidgets.kBooleanBox)
                        .getEntry();
        totalTagsEntry = cameraStatus.add("Total Tags", 0).getEntry();

        var nt = edu.wpi.first.networktables.NetworkTableInstance.getDefault();
        ntUsingVision = nt.getEntry("/AdvantageKit/Vision/usingVision");
        ntCameraASeesTarget = nt.getEntry("/AdvantageKit/Vision/CameraA/SeesTarget");
        ntCameraBSeesTarget = nt.getEntry("/AdvantageKit/Vision/CameraB/SeesTarget");
        ntCameraAMegatagCount = nt.getEntry("/AdvantageKit/Vision/CameraA/MegatagCount");
        ntCameraBMegatagCount = nt.getEntry("/AdvantageKit/Vision/CameraB/MegatagCount");
    }

    public void setAutoChooser(SendableChooser<Command> chooser) {
        Shuffleboard.getTab("Competition")
                .add("Auto Mode", chooser)
                .withWidget(BuiltInWidgets.kComboBoxChooser)
                .withSize(2, 1)
                .withPosition(2, 3);
    }

    public void update() {
        double matchTime = DriverStation.getMatchTime();
        if (matchTime >= 0) {
            matchTimeEntry.setDouble(matchTime);
        }
        batteryVoltageEntry.setDouble(RobotController.getBatteryVoltage());
        enabledEntry.setBoolean(DriverStation.isEnabled());
        allianceEntry.setString(DriverStation.getAlliance().map(Enum::toString).orElse("Unknown"));
        String mode = "Disabled";
        if (DriverStation.isEnabled()) {
            if (DriverStation.isAutonomous()) {
                mode = "Auto";
            } else if (DriverStation.isTeleop()) {
                mode = "Teleop";
            } else if (DriverStation.isTest()) {
                mode = "Test";
            }
        }
        modeEntry.setString(mode);

        Pose2d pose = robotState.getLatestFieldToRobot().getValue();
        field.setRobotPose(pose);
        driveXEntry.setDouble(round(pose.getX(), 2));
        driveYEntry.setDouble(round(pose.getY(), 2));
        driveHeadingEntry.setDouble(round(pose.getRotation().getDegrees(), 1));
        var speeds = robotState.getLatestMeasuredFieldRelativeChassisSpeeds();
        driveSpeedEntry.setDouble(
                round(Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond), 2));

        visionUsingEntry.setBoolean(ntUsingVision.getBoolean(false));
        cameraASeesTargetEntry.setBoolean(ntCameraASeesTarget.getBoolean(false));
        cameraBSeesTargetEntry.setBoolean(ntCameraBSeesTarget.getBoolean(false));
        totalTagsEntry.setInteger(
                (int) ntCameraAMegatagCount.getInteger(0)
                        + (int) ntCameraBMegatagCount.getInteger(0));
    }

    public void sendNotification(NotificationLevel level, String title, String description) {
        Elastic.sendNotification(
                new Notification()
                        .withLevel(level)
                        .withTitle(title)
                        .withDescription(description)
                        .withDisplaySeconds(3.0));
    }

    public Field2d getField() {
        return field;
    }

    private static double round(double value, int decimalPlaces) {
        double factor = Math.pow(10, decimalPlaces);
        return Math.round(value * factor) / factor;
    }
}
