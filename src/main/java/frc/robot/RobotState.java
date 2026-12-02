package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.RobotBase;
import frc.robot.lib.util.ConcurrentTimeInterpolatableBuffer;
import frc.robot.lib.util.FieldConstants;
import frc.robot.lib.util.MathHelpers;
import frc.robot.lib.zones.FieldZones;
import frc.robot.subsystems.vision.VisionFieldPoseEstimate;
import java.util.Map;
import java.util.Optional;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import org.littletonrobotics.junction.Logger;

/** Tracks robot state including pose, velocities, and vision measurements. */
public class RobotState {
    public static final double LOOKBACK_TIME = 1.0;
    private static final int ZONE_DEBUG_LOG_DIVISOR = 5; // 10Hz

    private final Consumer<VisionFieldPoseEstimate> visionEstimateConsumer;

    public RobotState(Consumer<VisionFieldPoseEstimate> visionEstimateConsumer) {
        this.visionEstimateConsumer = visionEstimateConsumer;
        fieldToRobot.addSample(0.0, MathHelpers.kPose2dZero);
        driveYawAngularVelocity.addSample(0.0, 0.0);
    }

    // Robot pose in field coordinates over time.
    private final ConcurrentTimeInterpolatableBuffer<Pose2d> fieldToRobot =
            ConcurrentTimeInterpolatableBuffer.createBuffer(LOOKBACK_TIME);

    private final AtomicReference<ChassisSpeeds> measuredRobotRelativeChassisSpeeds =
            new AtomicReference<>(new ChassisSpeeds());
    private final AtomicReference<ChassisSpeeds> measuredFieldRelativeChassisSpeeds =
            new AtomicReference<>(new ChassisSpeeds());
    private final AtomicReference<ChassisSpeeds> desiredRobotRelativeChassisSpeeds =
            new AtomicReference<>(new ChassisSpeeds());
    private final AtomicReference<ChassisSpeeds> desiredFieldRelativeChassisSpeeds =
            new AtomicReference<>(new ChassisSpeeds());
    private final AtomicReference<ChassisSpeeds> fusedFieldRelativeChassisSpeeds =
            new AtomicReference<>(new ChassisSpeeds());

    private final AtomicInteger iteration = new AtomicInteger(0);
    private int zoneDebugLogCounter = 0;

    private double lastUsedMegatagTimestamp = 0.0;
    private Pose2d lastUsedMegatagPose = Pose2d.kZero;

    private final ConcurrentTimeInterpolatableBuffer<Double> driveYawAngularVelocity =
            ConcurrentTimeInterpolatableBuffer.createDoubleBuffer(LOOKBACK_TIME);
    private final ConcurrentTimeInterpolatableBuffer<Double> driveRollAngularVelocity =
            ConcurrentTimeInterpolatableBuffer.createDoubleBuffer(LOOKBACK_TIME);
    private final ConcurrentTimeInterpolatableBuffer<Double> drivePitchAngularVelocity =
            ConcurrentTimeInterpolatableBuffer.createDoubleBuffer(LOOKBACK_TIME);

    private final ConcurrentTimeInterpolatableBuffer<Double> drivePitchRads =
            ConcurrentTimeInterpolatableBuffer.createDoubleBuffer(LOOKBACK_TIME);
    private final ConcurrentTimeInterpolatableBuffer<Double> driveRollRads =
            ConcurrentTimeInterpolatableBuffer.createDoubleBuffer(LOOKBACK_TIME);
    private final ConcurrentTimeInterpolatableBuffer<Double> accelX =
            ConcurrentTimeInterpolatableBuffer.createDoubleBuffer(LOOKBACK_TIME);
    private final ConcurrentTimeInterpolatableBuffer<Double> accelY =
            ConcurrentTimeInterpolatableBuffer.createDoubleBuffer(LOOKBACK_TIME);

    private final AtomicBoolean enablePathCancel = new AtomicBoolean(false);

    private double autoStartTime = 0.0;

    private Optional<Pose2d> trajectoryTargetPose = Optional.empty();
    private Optional<Pose2d> trajectoryCurrentPose = Optional.empty();

    // ==================== Mechanism State for 3D Visualization ====================
    // Subsystems push their positions here; updateViz() reads them to build ComponentsPoseArray.
    private double intakeArmPositionRad = 0.0;
    private double leftTurretPositionRad = 0.0;
    private double leftHoodPositionRad = 0.0;
    private double rightTurretPositionRad = 0.0;
    private double rightHoodPositionRad = 0.0;

    // Zone state tracking for logging
    private BooleanSupplier inTrenchZoneSupplier = () -> false;

    // Zeroed component positions from config.json (negated to compensate for AdvantageScope
    // model offsets). Order: 0=Intake, 1=Right Turret, 2=Right Hood, 3=Left Turret, 4=Left Hood
    private static final Translation3d INTAKE_ZEROED_POS = new Translation3d(0.187, 0.0, 0.4);
    private static final Translation3d LEFT_TURRET_ZEROED_POS =
            new Translation3d(-0.11, 0.2, 0.364);
    private static final Translation3d LEFT_HOOD_ZEROED_POS = new Translation3d(-0.241, 0.2, 0.421);
    private static final Translation3d RIGHT_TURRET_ZEROED_POS =
            new Translation3d(-0.11, -0.2, 0.364);
    private static final Translation3d RIGHT_HOOD_ZEROED_POS =
            new Translation3d(-0.241, -0.2, 0.421);

    // Offset from turret pivot to hood pivot (same magnitude for both sides).
    // When the turret yaws, this offset is rotated so the hood orbits the turret pivot.
    private static final Translation3d LEFT_TURRET_TO_HOOD =
            LEFT_HOOD_ZEROED_POS.minus(LEFT_TURRET_ZEROED_POS);
    private static final Translation3d RIGHT_TURRET_TO_HOOD =
            RIGHT_HOOD_ZEROED_POS.minus(RIGHT_TURRET_ZEROED_POS);

    // Turret positions are reported in an aim-forward control frame, so no extra yaw offset is
    // applied in visualization.
    private static final double TURRET_YAW_OFFSET = 0.0;
    // Additional hood yaw visualization offset (radians).
    private static final double HOOD_YAW_OFFSET = 0.0;
    // Turret frame was flipped 180 deg in AScope; apply same flip to hood orbit offset.
    private static final double HOOD_ORBIT_OFFSET = Math.PI;

    // Component Pose3d fields (indices match config.json model order).
    // model_0: Intake, model_1: Right Turret, model_2: Right Hood,
    // model_3: Left Turret, model_4: Left Hood

    private final AtomicReference<Optional<Integer>> exclusiveTag =
            new AtomicReference<>(Optional.empty());

    public void setAutoStartTime(double timestamp) {
        autoStartTime = timestamp;
    }

    public double getAutoStartTime() {
        return autoStartTime;
    }

    public void enablePathCancel() {
        enablePathCancel.set(true);
    }

    public void disablePathCancel() {
        enablePathCancel.set(false);
    }

    public boolean getPathCancel() {
        return enablePathCancel.get();
    }

    public void addOdometryMeasurement(double timestamp, Pose2d pose) {
        fieldToRobot.addSample(timestamp, pose);
    }

    public void incrementIterationCount() {
        iteration.incrementAndGet();
    }

    public void addDriveMotionMeasurements(
            double timestamp,
            double angularRollRadsPerS,
            double angularPitchRadsPerS,
            double angularYawRadsPerS,
            double pitchRads,
            double rollRads,
            double accelX,
            double accelY,
            ChassisSpeeds desiredRobotRelativeChassisSpeeds,
            ChassisSpeeds desiredFieldRelativeSpeeds,
            ChassisSpeeds measuredSpeeds,
            ChassisSpeeds measuredFieldRelativeSpeeds,
            ChassisSpeeds fusedFieldRelativeSpeeds) {
        this.driveRollAngularVelocity.addSample(timestamp, angularRollRadsPerS);
        this.drivePitchAngularVelocity.addSample(timestamp, angularPitchRadsPerS);
        this.driveYawAngularVelocity.addSample(timestamp, angularYawRadsPerS);
        this.drivePitchRads.addSample(timestamp, pitchRads);
        this.driveRollRads.addSample(timestamp, rollRads);
        this.accelY.addSample(timestamp, accelY);
        this.accelX.addSample(timestamp, accelX);
        this.desiredRobotRelativeChassisSpeeds.set(desiredRobotRelativeChassisSpeeds);
        this.desiredFieldRelativeChassisSpeeds.set(desiredFieldRelativeSpeeds);
        this.measuredRobotRelativeChassisSpeeds.set(measuredSpeeds);
        this.measuredFieldRelativeChassisSpeeds.set(measuredFieldRelativeSpeeds);
        this.fusedFieldRelativeChassisSpeeds.set(fusedFieldRelativeSpeeds);
    }

    public Map.Entry<Double, Pose2d> getLatestFieldToRobot() {
        return fieldToRobot.getLatest();
    }

    /**
     * Predicts robot's future pose based on current velocity.
     *
     * @param lookaheadTimeS How far ahead to predict (seconds)
     */
    public Pose2d getPredictedFieldToRobot(double lookaheadTimeS) {
        Pose2d pose =
                Optional.ofNullable(getLatestFieldToRobot())
                        .map(Map.Entry::getValue)
                        .orElse(MathHelpers.kPose2dZero);
        var delta = getLatestRobotRelativeChassisSpeed().times(lookaheadTimeS);
        return pose.exp(
                new Twist2d(
                        delta.vxMetersPerSecond,
                        delta.vyMetersPerSecond,
                        delta.omegaRadiansPerSecond));
    }

    /**
     * Like getPredictedFieldToRobot but caps negative X velocity to zero. Used for non-holonomic
     * planning.
     */
    public Pose2d getPredictedCappedFieldToRobot(double lookaheadTimeS) {
        Pose2d pose =
                Optional.ofNullable(getLatestFieldToRobot())
                        .map(Map.Entry::getValue)
                        .orElse(MathHelpers.kPose2dZero);
        var delta = getLatestRobotRelativeChassisSpeed().times(lookaheadTimeS);
        return pose.exp(
                new Twist2d(
                        Math.max(0.0, delta.vxMetersPerSecond),
                        Math.max(0.0, delta.vyMetersPerSecond),
                        delta.omegaRadiansPerSecond));
    }

    public Optional<Pose2d> getFieldToRobot(double timestamp) {
        return fieldToRobot.getSample(timestamp);
    }

    public ChassisSpeeds getLatestMeasuredFieldRelativeChassisSpeeds() {
        return measuredFieldRelativeChassisSpeeds.get();
    }

    public ChassisSpeeds getLatestRobotRelativeChassisSpeed() {
        return measuredRobotRelativeChassisSpeeds.get();
    }

    public ChassisSpeeds getLatestDesiredRobotRelativeChassisSpeeds() {
        return desiredRobotRelativeChassisSpeeds.get();
    }

    public ChassisSpeeds getLatestDesiredFieldRelativeChassisSpeed() {
        return desiredFieldRelativeChassisSpeeds.get();
    }

    public ChassisSpeeds getLatestFusedFieldRelativeChassisSpeed() {
        return fusedFieldRelativeChassisSpeeds.get();
    }

    public ChassisSpeeds getLatestFusedRobotRelativeChassisSpeed() {
        var speeds = getLatestRobotRelativeChassisSpeed();
        speeds.omegaRadiansPerSecond =
                getLatestFusedFieldRelativeChassisSpeed().omegaRadiansPerSecond;
        return speeds;
    }

    private Optional<Double> getMaxAbsValueInRange(
            ConcurrentTimeInterpolatableBuffer<Double> buffer, double minTime, double maxTime) {
        var submap = buffer.getInternalBuffer().subMap(minTime, true, maxTime, true);
        if (submap.isEmpty()) {
            return Optional.empty();
        }

        double min = Double.POSITIVE_INFINITY;
        double max = Double.NEGATIVE_INFINITY;
        for (double value : submap.values()) {
            if (value < min) {
                min = value;
            }
            if (value > max) {
                max = value;
            }
        }

        return Optional.of(Math.abs(max) >= Math.abs(min) ? max : min);
    }

    public Optional<Double> getMaxAbsDriveYawAngularVelocityInRange(
            double minTime, double maxTime) {
        // Gyro yaw rate isn't set in sim for all models; fall back to measured omega when needed.
        if (RobotBase.isReal()) {
            return getMaxAbsValueInRange(driveYawAngularVelocity, minTime, maxTime);
        }
        return Optional.of(measuredRobotRelativeChassisSpeeds.get().omegaRadiansPerSecond);
    }

    public Optional<Double> getMaxAbsDrivePitchAngularVelocityInRange(
            double minTime, double maxTime) {
        return getMaxAbsValueInRange(drivePitchAngularVelocity, minTime, maxTime);
    }

    public Optional<Double> getMaxAbsDriveRollAngularVelocityInRange(
            double minTime, double maxTime) {
        return getMaxAbsValueInRange(driveRollAngularVelocity, minTime, maxTime);
    }

    public void updateMegatagEstimate(VisionFieldPoseEstimate megatagEstimate) {
        lastUsedMegatagTimestamp = megatagEstimate.getTimestampSeconds();
        lastUsedMegatagPose = megatagEstimate.getVisionRobotPoseMeters();
        visionEstimateConsumer.accept(megatagEstimate);
    }

    public double lastUsedMegatagTimestamp() {
        return lastUsedMegatagTimestamp;
    }

    public Pose2d lastUsedMegatagPose() {
        return lastUsedMegatagPose;
    }

    // Cached alliance color to avoid repeated DriverStation calls per loop
    private boolean cachedIsRedAlliance = false;
    private int allianceCacheIterationCount = -1;

    public boolean isRedAlliance() {
        int currentIteration = iteration.get();
        if (currentIteration != allianceCacheIterationCount) {
            allianceCacheIterationCount = currentIteration;
            var alliance = DriverStation.getAlliance();
            cachedIsRedAlliance = alliance.isPresent() && alliance.get() == Alliance.Red;
        }
        return cachedIsRedAlliance;
    }

    public void updateLogger() {
        // Cache lastEntry() results to avoid double lookups per buffer
        var yawEntry = driveYawAngularVelocity.getInternalBuffer().lastEntry();
        if (yawEntry != null) {
            Logger.recordOutput("RobotState/YawAngularVelocity", yawEntry.getValue());
        }
        var rollVelEntry = driveRollAngularVelocity.getInternalBuffer().lastEntry();
        if (rollVelEntry != null) {
            Logger.recordOutput("RobotState/RollAngularVelocity", rollVelEntry.getValue());
        }
        var pitchVelEntry = drivePitchAngularVelocity.getInternalBuffer().lastEntry();
        if (pitchVelEntry != null) {
            Logger.recordOutput("RobotState/PitchAngularVelocity", pitchVelEntry.getValue());
        }
        var pitchEntry = drivePitchRads.getInternalBuffer().lastEntry();
        if (pitchEntry != null) {
            Logger.recordOutput("RobotState/PitchRads", pitchEntry.getValue());
        }
        var rollEntry = driveRollRads.getInternalBuffer().lastEntry();
        if (rollEntry != null) {
            Logger.recordOutput("RobotState/RollRads", rollEntry.getValue());
        }
        var accelXEntry = accelX.getInternalBuffer().lastEntry();
        if (accelXEntry != null) {
            Logger.recordOutput("RobotState/AccelX", accelXEntry.getValue());
        }
        var accelYEntry = accelY.getInternalBuffer().lastEntry();
        if (accelYEntry != null) {
            Logger.recordOutput("RobotState/AccelY", accelYEntry.getValue());
        }
        Logger.recordOutput(
                "RobotState/DesiredChassisSpeedFieldFrame",
                getLatestDesiredFieldRelativeChassisSpeed());
        Logger.recordOutput(
                "RobotState/DesiredChassisSpeedRobotFrame",
                getLatestDesiredRobotRelativeChassisSpeeds());
        Logger.recordOutput(
                "RobotState/MeasuredChassisSpeedFieldFrame",
                getLatestMeasuredFieldRelativeChassisSpeeds());
        Logger.recordOutput(
                "RobotState/FusedChassisSpeedFieldFrame",
                getLatestFusedFieldRelativeChassisSpeed());

        // Log zone states
        Logger.recordOutput("RobotState/InTrenchZone", inTrenchZoneSupplier.getAsBoolean());

        // Log zone debug info for visualization
        var latestPose = getLatestFieldToRobot();
        if (latestPose != null
                && latestPose.getValue() != null
                && (++zoneDebugLogCounter % ZONE_DEBUG_LOG_DIVISOR == 0)) {
            FieldZones.logZoneDebugInfo(latestPose.getValue().getTranslation());
        }
    }

    // ==================== Mechanism State Setters ====================

    public void setIntakeArmPosition(double positionRad) {
        this.intakeArmPositionRad = positionRad;
    }

    public void setLeftTurretPosition(double positionRad) {
        this.leftTurretPositionRad = positionRad;
    }

    public void setLeftHoodPosition(double positionRad) {
        this.leftHoodPositionRad = positionRad;
    }

    public void setRightTurretPosition(double positionRad) {
        this.rightTurretPositionRad = positionRad;
    }

    public void setRightHoodPosition(double positionRad) {
        this.rightHoodPositionRad = positionRad;
    }

    // ==================== Zone State ====================

    /**
     * Sets the supplier for determining if the robot is in a trench zone. Used for logging in
     * AdvantageScope.
     *
     * @param supplier A BooleanSupplier that returns true when in a trench zone
     */
    public void setInTrenchZoneSupplier(BooleanSupplier supplier) {
        this.inTrenchZoneSupplier = supplier;
    }

    /**
     * Checks if the robot is currently in a trench zone.
     *
     * @return True if in a trench zone
     */
    public boolean isInTrenchZone() {
        return inTrenchZoneSupplier.getAsBoolean();
    }

    // ==================== 3D Visualization ====================

    /**
     * Updates 3D component poses for AdvantageScope visualization. Array indices map to config.json
     * model order:
     *
     * <ul>
     *   <li>0: Intake (arm pitch)
     *   <li>1: Right Turret (yaw) — config.json -Y mesh
     *   <li>2: Right Hood (turret yaw + hood pitch) — config.json -Y mesh
     *   <li>3: Left Turret (yaw) — config.json +Y mesh
     *   <li>4: Left Hood (turret yaw + hood pitch) — config.json +Y mesh
     * </ul>
     *
     * <p>Called once per loop from Robot.robotPeriodic().
     */
    public void updateViz() {
        // Turret yaw is already in the control frame used across shooter code.
        double leftVizYaw = leftTurretPositionRad + TURRET_YAW_OFFSET;
        double rightVizYaw = rightTurretPositionRad + TURRET_YAW_OFFSET;
        double leftHoodYaw = leftVizYaw + HOOD_YAW_OFFSET;
        double rightHoodYaw = rightVizYaw + HOOD_YAW_OFFSET;

        // model_0: Intake arm pivots in pitch
        Pose3d intakePose3d =
                new Pose3d(INTAKE_ZEROED_POS, new Rotation3d(0.0, intakeArmPositionRad, 0.0));

        // model_1: Right turret rotates in yaw
        Pose3d rightTurretPose3d =
                new Pose3d(RIGHT_TURRET_ZEROED_POS, new Rotation3d(0.0, 0.0, rightVizYaw));

        // model_2: Right hood orbits the right turret pivot, then pitches
        Pose3d rightHoodPose3d =
                new Pose3d(
                        RIGHT_TURRET_ZEROED_POS.plus(
                                RIGHT_TURRET_TO_HOOD.rotateBy(
                                        new Rotation3d(0.0, 0.0, rightVizYaw + HOOD_ORBIT_OFFSET))),
                        new Rotation3d(0.0, rightHoodPositionRad, rightHoodYaw));

        // model_3: Left turret rotates in yaw
        Pose3d leftTurretPose3d =
                new Pose3d(LEFT_TURRET_ZEROED_POS, new Rotation3d(0.0, 0.0, leftVizYaw));

        // model_4: Left hood orbits the left turret pivot, then pitches
        Pose3d leftHoodPose3d =
                new Pose3d(
                        LEFT_TURRET_ZEROED_POS.plus(
                                LEFT_TURRET_TO_HOOD.rotateBy(
                                        new Rotation3d(0.0, 0.0, leftVizYaw + HOOD_ORBIT_OFFSET))),
                        new Rotation3d(0.0, leftHoodPositionRad, leftHoodYaw));

        Logger.recordOutput(
                "ComponentsPoseArray",
                new Pose3d[] {
                    intakePose3d,
                    rightTurretPose3d,
                    rightHoodPose3d,
                    leftTurretPose3d,
                    leftHoodPose3d
                });
    }

    public void setExclusiveTag(int id) {
        exclusiveTag.set(Optional.of(id));
    }

    public void clearExclusiveTag() {
        exclusiveTag.set(Optional.empty());
    }

    public Optional<Integer> getExclusiveTag() {
        return exclusiveTag.get();
    }

    public void setTrajectoryTargetPose(Pose2d pose) {
        trajectoryTargetPose = Optional.of(pose);
    }

    public Optional<Pose2d> getTrajectoryTargetPose() {
        return trajectoryTargetPose;
    }

    public void setTrajectoryCurrentPose(Pose2d pose) {
        trajectoryCurrentPose = Optional.of(pose);
    }

    public Optional<Pose2d> getTrajectoryCurrentPose() {
        return trajectoryCurrentPose;
    }

    public double getDrivePitchRadians() {
        var entry = drivePitchRads.getInternalBuffer().lastEntry();
        if (entry != null) {
            return entry.getValue();
        }
        return 0.0;
    }

    public double getDriveRollRadians() {
        var entry = driveRollRads.getInternalBuffer().lastEntry();
        if (entry != null) {
            return entry.getValue();
        }
        return 0.0;
    }

    public static boolean onOpponentSide(boolean isRedAlliance, Pose2d pose) {
        return (isRedAlliance
                        && pose.getTranslation().getX()
                                < FieldConstants.fieldLength / 2 - FieldConstants.kMidlineBuffer)
                || (!isRedAlliance
                        && pose.getTranslation().getX()
                                > FieldConstants.fieldLength / 2 + FieldConstants.kMidlineBuffer);
    }

    public boolean onOpponentSide() {
        return onOpponentSide(isRedAlliance(), getLatestFieldToRobot().getValue());
    }
}
