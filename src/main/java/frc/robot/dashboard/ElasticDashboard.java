package frc.robot.dashboard;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.networktables.GenericEntry;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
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
import frc.robot.lib.util.FieldConstants;
import frc.robot.subsystems.shooter.ShooterSetpoints;
import frc.robot.util.Elastic;
import frc.robot.util.Elastic.Notification;
import frc.robot.util.Elastic.NotificationLevel;
import frc.robot.util.HubShiftUtil;
import frc.robot.util.HubShiftUtil.ShiftInfo;
import java.util.Map;

/**
 * Dashboard integration for the Elastic Dashboard using Shuffleboard layouts.
 *
 * <p>Organizes telemetry into tabs:
 *
 * <ul>
 *   <li>Competition - Critical match information for drivers
 *   <li>Drive - Swerve drive telemetry and field visualization
 *   <li>Vision - Camera status and pose estimation data
 *   <li>Hub Shift - Current shift state, active status, and countdown timer
 * </ul>
 *
 * @see <a href="https://github.com/Gold872/elastic-dashboard">Elastic Dashboard</a>
 */
public class ElasticDashboard {
    private final RobotState robotState;
    private final Field2d field = new Field2d();

    // Competition tab entries
    private final GenericEntry matchTimeEntry;
    private final GenericEntry batteryVoltageEntry;
    private final GenericEntry allianceEntry;
    private final GenericEntry enabledEntry;
    private final GenericEntry modeEntry;

    // Drive tab entries
    private final GenericEntry driveXEntry;
    private final GenericEntry driveYEntry;
    private final GenericEntry driveHeadingEntry;
    private final GenericEntry driveSpeedEntry;

    // Vision tab entries
    private final GenericEntry visionUsingEntry;
    private final GenericEntry cameraASeesTargetEntry;
    private final GenericEntry cameraBSeesTargetEntry;
    private final GenericEntry totalTagsEntry;

    // Hub Shift tab entries
    private final GenericEntry shiftStateEntry;
    private final GenericEntry shiftActiveEntry;
    private final GenericEntry shiftTimeRemainingEntry;
    private final GenericEntry shiftTimeElapsedEntry;
    private final GenericEntry firstActiveAllianceEntry;
    private final GenericEntry currentShiftAllianceEntry;
    private final GenericEntry distanceToHubEntry;
    private final GenericEntry inShootingRangeEntry;
    private final GenericEntry hubScoreCountEntry;
    private final GenericEntry shiftCountdownEntry;

    private int hubScoreCount = 0;
    private boolean prevShiftActive = false;

    // Cached NetworkTables entries for vision tab (avoid string lookups every loop)
    private final edu.wpi.first.networktables.NetworkTableEntry ntUsingVision;
    private final edu.wpi.first.networktables.NetworkTableEntry ntCameraASeesTarget;
    private final edu.wpi.first.networktables.NetworkTableEntry ntCameraBSeesTarget;
    private final edu.wpi.first.networktables.NetworkTableEntry ntCameraAMegatagCount;
    private final edu.wpi.first.networktables.NetworkTableEntry ntCameraBMegatagCount;

    public ElasticDashboard(RobotState robotState) {
        this.robotState = robotState;

        // ==================== Competition Tab ====================
        ShuffleboardTab competitionTab = Shuffleboard.getTab("Competition");

        // Match status layout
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

        // Robot status layout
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

        // Field visualization on competition tab
        competitionTab
                .add("Field", field)
                .withWidget(BuiltInWidgets.kField)
                .withSize(5, 3)
                .withPosition(4, 0);

        // ==================== Drive Tab ====================
        ShuffleboardTab driveTab = Shuffleboard.getTab("Drive");

        // Pose layout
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

        // Field on drive tab
        driveTab.add("Field", field)
                .withWidget(BuiltInWidgets.kField)
                .withSize(5, 3)
                .withPosition(2, 0);

        // ==================== Vision Tab ====================
        ShuffleboardTab visionTab = Shuffleboard.getTab("Vision");

        // Vision status layout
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

        // Camera status layout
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

        // ==================== Hub Shift Tab ====================
        ShuffleboardTab hubShiftTab = Shuffleboard.getTab("Hub Shift");

        ShuffleboardLayout shiftStatus =
                hubShiftTab
                        .getLayout("Shift Status", BuiltInLayouts.kList)
                        .withSize(2, 4)
                        .withPosition(0, 0)
                        .withProperties(Map.of("Label position", "TOP"));

        shiftStateEntry = shiftStatus.add("Current Shift", "DISABLED").getEntry();

        shiftActiveEntry =
                shiftStatus
                        .add("Hub Active", false)
                        .withWidget(BuiltInWidgets.kBooleanBox)
                        .getEntry();

        shiftTimeRemainingEntry =
                shiftStatus
                        .add("Time Remaining (s)", 0.0)
                        .withWidget(BuiltInWidgets.kNumberBar)
                        .withProperties(Map.of("Min", 0, "Max", 30))
                        .getEntry();

        shiftTimeElapsedEntry = shiftStatus.add("Time Elapsed (s)", 0.0).getEntry();

        firstActiveAllianceEntry =
                hubShiftTab
                        .add("First Active Alliance", "Unknown")
                        .withSize(2, 1)
                        .withPosition(2, 0)
                        .getEntry();

        currentShiftAllianceEntry = shiftStatus.add("Active Alliance", "Unknown").getEntry();

        // Shift countdown — shows seconds until the next shift change
        shiftCountdownEntry =
                hubShiftTab
                        .getLayout("Shift Countdown", BuiltInLayouts.kList)
                        .withSize(2, 2)
                        .withPosition(2, 1)
                        .withProperties(Map.of("Label position", "TOP"))
                        .add("Next Change (s)", 0.0)
                        .withWidget(BuiltInWidgets.kNumberBar)
                        .withProperties(Map.of("Min", 0, "Max", 30))
                        .getEntry();

        // Scoring info layout
        ShuffleboardLayout scoringLayout =
                hubShiftTab
                        .getLayout("Scoring Info", BuiltInLayouts.kList)
                        .withSize(2, 3)
                        .withPosition(4, 0)
                        .withProperties(Map.of("Label position", "TOP"));

        distanceToHubEntry =
                scoringLayout
                        .add("Distance to Hub (m)", 0.0)
                        .withWidget(BuiltInWidgets.kNumberBar)
                        .withProperties(
                                Map.of(
                                        "Min", 0,
                                        "Max", 8))
                        .getEntry();

        inShootingRangeEntry =
                scoringLayout
                        .add("In Shooting Range", false)
                        .withWidget(BuiltInWidgets.kBooleanBox)
                        .getEntry();

        hubScoreCountEntry = scoringLayout.add("Hub Score Count", 0).getEntry();

        // Cache NT entries for vision tab to avoid string lookups every loop
        var nt = edu.wpi.first.networktables.NetworkTableInstance.getDefault();
        ntUsingVision = nt.getEntry("/AdvantageKit/Vision/usingVision");
        ntCameraASeesTarget = nt.getEntry("/AdvantageKit/Vision/CameraA/SeesTarget");
        ntCameraBSeesTarget = nt.getEntry("/AdvantageKit/Vision/CameraB/SeesTarget");
        ntCameraAMegatagCount = nt.getEntry("/AdvantageKit/Vision/CameraA/MegatagCount");
        ntCameraBMegatagCount = nt.getEntry("/AdvantageKit/Vision/CameraB/MegatagCount");
    }

    /**
     * Sets the auto chooser for the dashboard.
     *
     * @param chooser the SendableChooser for autonomous mode selection
     */
    public void setAutoChooser(SendableChooser<Command> chooser) {
        Shuffleboard.getTab("Competition")
                .add("Auto Mode", chooser)
                .withWidget(BuiltInWidgets.kComboBoxChooser)
                .withSize(2, 1)
                .withPosition(2, 3);
    }

    /** Updates all dashboard values. Should be called from Robot.robotPeriodic(). */
    public void update() {
        updateCompetitionTab();
        updateDriveTab();
        updateVisionTab();
        updateHubShiftTab();
    }

    private void updateCompetitionTab() {
        double matchTime = DriverStation.getMatchTime();
        if (matchTime >= 0) {
            matchTimeEntry.setDouble(matchTime);
        }

        batteryVoltageEntry.setDouble(RobotController.getBatteryVoltage());
        enabledEntry.setBoolean(DriverStation.isEnabled());

        var alliance = DriverStation.getAlliance();
        allianceEntry.setString(alliance.map(Enum::toString).orElse("Unknown"));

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

        // Update field pose
        Pose2d pose = robotState.getLatestFieldToRobot().getValue();
        field.setRobotPose(pose);
    }

    private void updateDriveTab() {
        Pose2d pose = robotState.getLatestFieldToRobot().getValue();

        driveXEntry.setDouble(round(pose.getX(), 2));
        driveYEntry.setDouble(round(pose.getY(), 2));
        driveHeadingEntry.setDouble(round(pose.getRotation().getDegrees(), 1));

        var chassisSpeeds = robotState.getLatestMeasuredFieldRelativeChassisSpeeds();
        double speed = Math.hypot(chassisSpeeds.vxMetersPerSecond, chassisSpeeds.vyMetersPerSecond);
        driveSpeedEntry.setDouble(round(speed, 2));
    }

    private void updateHubShiftTab() {
        ShiftInfo shiftInfo = HubShiftUtil.getOfficialShiftInfo();
        shiftStateEntry.setString(shiftInfo.currentShift().name());
        shiftActiveEntry.setBoolean(shiftInfo.active());
        shiftTimeRemainingEntry.setDouble(round(shiftInfo.remainingTime(), 1));
        shiftTimeElapsedEntry.setDouble(round(shiftInfo.elapsedTime(), 1));
        firstActiveAllianceEntry.setString(HubShiftUtil.getFirstActiveAlliance().name());

        // Which alliance currently owns the active shift
        Alliance firstActive = HubShiftUtil.getFirstActiveAlliance();
        Alliance ourAlliance = DriverStation.getAlliance().orElse(Alliance.Blue);
        if (shiftInfo.active()) {
            // If first active matches our alliance and schedule says active, it's ours
            currentShiftAllianceEntry.setString(
                    firstActive == ourAlliance
                            ? ourAlliance.name()
                            : getOppositeAlliance(ourAlliance).name());
        } else {
            currentShiftAllianceEntry.setString("INACTIVE");
        }

        // Shift countdown bar
        shiftCountdownEntry.setDouble(round(Math.max(0.0, shiftInfo.remainingTime()), 1));

        // Distance to hub
        Pose2d pose = robotState.getLatestFieldToRobot().getValue();
        Translation2d hubPosition =
                robotState.isRedAlliance()
                        ? FieldConstants.Hub.oppTopCenterPoint.toTranslation2d()
                        : FieldConstants.Hub.topCenterPoint.toTranslation2d();
        double distanceToHub = pose.getTranslation().getDistance(hubPosition);
        distanceToHubEntry.setDouble(round(distanceToHub, 2));
        inShootingRangeEntry.setBoolean(ShooterSetpoints.isInRange(distanceToHub));

        // Hub score counter — increments each time shift transitions from active to inactive
        if (prevShiftActive && !shiftInfo.active()) {
            hubScoreCount++;
        }
        prevShiftActive = shiftInfo.active();
        hubScoreCountEntry.setInteger(hubScoreCount);
    }

    private static Alliance getOppositeAlliance(Alliance alliance) {
        return alliance == Alliance.Blue ? Alliance.Red : Alliance.Blue;
    }

    private void updateVisionTab() {
        // Vision data is logged via AdvantageKit, these are summary indicators
        // Read from cached NetworkTables entries (avoid string lookups every loop)
        visionUsingEntry.setBoolean(ntUsingVision.getBoolean(false));
        cameraASeesTargetEntry.setBoolean(ntCameraASeesTarget.getBoolean(false));
        cameraBSeesTargetEntry.setBoolean(ntCameraBSeesTarget.getBoolean(false));
        totalTagsEntry.setInteger(
                (int) ntCameraAMegatagCount.getInteger(0)
                        + (int) ntCameraBMegatagCount.getInteger(0));
    }

    /**
     * Sends a notification to the Elastic dashboard.
     *
     * @param level the notification level
     * @param title the notification title
     * @param description the notification description
     */
    public void sendNotification(NotificationLevel level, String title, String description) {
        Elastic.sendNotification(
                new Notification()
                        .withLevel(level)
                        .withTitle(title)
                        .withDescription(description)
                        .withDisplaySeconds(3.0));
    }

    /** Gets the Field2d for trajectory visualization. */
    public Field2d getField() {
        return field;
    }

    private static double round(double value, int decimalPlaces) {
        double factor = Math.pow(10, decimalPlaces);
        return Math.round(value * factor) / factor;
    }
}
