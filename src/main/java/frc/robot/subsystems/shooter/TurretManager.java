package frc.robot.subsystems.shooter;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotState;
import frc.robot.dashboard.tuning.TunableValues;
import frc.robot.lib.util.FieldConstants;
import frc.robot.subsystems.shooter.turret.Turret;
import frc.robot.subsystems.shooter.turret.TurretConstants;
import frc.robot.subsystems.shooter.turret.TurretConstants.TurretSide;
import frc.robot.util.LoggedTunableNumber;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

/**
 * TurretManager coordinates both shooter units and owns all aiming + launch compensation logic.
 *
 * <p>Pipeline per turret:
 *
 * <ul>
 *   <li>Field-relative angle/velocity solve with launch-on-the-move compensation
 *   <li>Robot-relative conversion by subtracting robot heading and yaw rate
 *   <li>Mechanism unwrapping within soft limits
 *   <li>Direct mechanism setpoint command to Talon Motion Magic Expo
 * </ul>
 */
public class TurretManager extends SubsystemBase {

    /** Per-turret control state for unwrapping. */
    private static class TurretControlState {
        private boolean initialized = false;
        private double mechanismGoalRad = 0.0;
        private boolean wrapOptimizationEnabled = false;
        private double wrapOptimizationResetTimestampSec = 0.0;
        private int rearSeamSign = 1;
        private boolean deadzoneHoldActive = false;

        void initialize(double positionRad, double timestampSec) {
            initialized = true;
            mechanismGoalRad = positionRad;
            rearSeamSign = positionRad >= 0.0 ? 1 : -1;
            resetWrapOptimization(timestampSec);
        }

        void resetWrapOptimization(double timestampSec) {
            wrapOptimizationEnabled = false;
            wrapOptimizationResetTimestampSec = timestampSec;
        }

        void resetTransientModes(double timestampSec) {
            resetWrapOptimization(timestampSec);
            deadzoneHoldActive = false;
        }
    }

    /** Solved target state for one turret before profiling. */
    private record TurretTargetSolution(
            double mechanismGoalRad,
            double robotRelativeVelocityRadPerSec,
            double solvedRobotRelativeVelocityRadPerSec,
            double lookaheadDistanceMeters,
            double timeOfFlightSec,
            double fieldRelativeAngleRad,
            double fieldRelativeVelocityRadPerSec,
            double rawRobotRelativeGoalRad,
            double seamLatchedRobotRelativeGoalRad,
            double noWrapMechanismGoalRad,
            double wrapOptimizedMechanismGoalRad,
            boolean wrapOptimizationEnabled,
            boolean usingWrapOptimizedGoal,
            Pose2d currentTurretFieldPose,
            Pose2d lookaheadShotPose,
            Pose2d[] lookaheadIterationShotPoses) {}

    private final ShootingUnit leftUnit;
    private final ShootingUnit rightUnit;
    private final RobotState robotState;
    private final BooleanSupplier launchActiveSupplier;
    private final BooleanSupplier turretMotionAllowedSupplier;

    private final TurretControlState leftState = new TurretControlState();
    private final TurretControlState rightState = new TurretControlState();

    // Target supplier for dynamic evaluation
    private Supplier<Translation2d> targetSupplier = null;
    private boolean shootingEnabled = false;

    private static final Pose2d[] EMPTY_POSE_ARRAY = new Pose2d[0];
    private static final Pose2d ZERO_POSE2D = new Pose2d();
    private static final LoggedTunableNumber DETAIL_LOGGING_ENABLED =
            new LoggedTunableNumber("Perf/TurretDetailLoggingEnabled", 0.0);

    /**
     * Creates a TurretManager with launch mode fixed to TRACKING.
     *
     * @param leftUnit The left shooting unit
     * @param rightUnit The right shooting unit
     * @param robotState Shared robot state
     */
    public TurretManager(ShootingUnit leftUnit, ShootingUnit rightUnit, RobotState robotState) {
        this(leftUnit, rightUnit, robotState, () -> false, () -> true);
    }

    /**
     * Creates a TurretManager.
     *
     * @param leftUnit The left shooting unit
     * @param rightUnit The right shooting unit
     * @param robotState Shared robot state
     * @param launchActiveSupplier True while balls are actively being fed/launched
     */
    public TurretManager(
            ShootingUnit leftUnit,
            ShootingUnit rightUnit,
            RobotState robotState,
            BooleanSupplier launchActiveSupplier) {
        this(leftUnit, rightUnit, robotState, launchActiveSupplier, () -> true);
    }

    /**
     * Creates a TurretManager.
     *
     * @param leftUnit The left shooting unit
     * @param rightUnit The right shooting unit
     * @param robotState Shared robot state
     * @param launchActiveSupplier True while balls are actively being fed/launched
     * @param turretMotionAllowedSupplier True when turret rotation is mechanically safe
     */
    public TurretManager(
            ShootingUnit leftUnit,
            ShootingUnit rightUnit,
            RobotState robotState,
            BooleanSupplier launchActiveSupplier,
            BooleanSupplier turretMotionAllowedSupplier) {
        this.leftUnit = leftUnit;
        this.rightUnit = rightUnit;
        this.robotState = robotState;
        this.launchActiveSupplier = launchActiveSupplier;
        this.turretMotionAllowedSupplier = turretMotionAllowedSupplier;

        // Keep a default target active from startup so lookahead state is warm
        // as soon as shooting is enabled.
        trackHub();
    }

    @Override
    public void periodic() {
        boolean detailedLoggingThisLoop = DETAIL_LOGGING_ENABLED.get() > 0.5;
        Logger.recordOutput("Shooter/Manager/DetailLoggingEnabled", detailedLoggingThisLoop);

        // Turrets are not SubsystemBase, so update explicitly.
        leftUnit.periodic();
        rightUnit.periodic();

        // Propagate shot tuning mode from dashboard to both units
        boolean shotTuning = TunableValues.shotTuningEnabled.get() > 0.5;
        leftUnit.setTuningMode(shotTuning);
        rightUnit.setTuningMode(shotTuning);
        Logger.recordOutput("Shooter/Manager/ShotTuningMode", shotTuning);

        // Propagate launch active state to flywheels for phase-based control.
        boolean launchActive = launchActiveSupplier.getAsBoolean();
        leftUnit.getFlywheel().setLaunchActive(launchActive);
        rightUnit.getFlywheel().setLaunchActive(launchActive);

        // Cache target for this cycle to avoid calling the supplier multiple times
        Translation2d cachedTarget = (targetSupplier != null) ? targetSupplier.get() : null;
        boolean turretMotionAllowed = turretMotionAllowedSupplier.getAsBoolean();

        if (cachedTarget != null) {
            updateTurret(
                    leftUnit,
                    TurretSide.LEFT,
                    leftState,
                    cachedTarget,
                    detailedLoggingThisLoop,
                    turretMotionAllowed);
            updateTurret(
                    rightUnit,
                    TurretSide.RIGHT,
                    rightState,
                    cachedTarget,
                    detailedLoggingThisLoop,
                    turretMotionAllowed);

            Logger.recordOutput(
                    "Shooter/Manager/TargetPosition",
                    new Pose2d(
                            cachedTarget,
                            robotState.getLatestFieldToRobot().getValue().getRotation()));
        } else {
            Logger.recordOutput("Shooter/Manager/TargetPosition", ZERO_POSE2D);
        }

        Logger.recordOutput("Shooter/Manager/BothAtTarget", areBothAtTarget());
        Logger.recordOutput("Shooter/Manager/HasTarget", targetSupplier != null);
        Logger.recordOutput("Shooter/Manager/ShootingEnabled", shootingEnabled);
        Logger.recordOutput("Shooter/Manager/LaunchActive", launchActive);
        Logger.recordOutput("Shooter/Manager/TurretMotionAllowed", turretMotionAllowed);
    }

    private void updateTurret(
            ShootingUnit unit,
            TurretSide side,
            TurretControlState state,
            Translation2d targetFieldPosition,
            boolean detailedLoggingThisLoop,
            boolean turretMotionAllowed) {
        Turret turret = unit.getTurret();
        double timestampSec = Timer.getFPGATimestamp();
        double currentPositionRad = turret.getPositionRad();

        if (!state.initialized) {
            state.initialize(currentPositionRad, timestampSec);
        }

        if (!turretMotionAllowed) {
            state.resetTransientModes(timestampSec);
            state.mechanismGoalRad = currentPositionRad;
            turret.holdPosition(currentPositionRad);

            String logPrefix = "Shooter/" + side.logPrefix + "/Turret/";
            Logger.recordOutput(logPrefix + "BlockedByIntake", true);
            Logger.recordOutput(logPrefix + "DeadzoneHoldActive", false);
            Logger.recordOutput(logPrefix + "MechanismGoalRad", currentPositionRad);
            Logger.recordOutput(logPrefix + "SetpointRad", currentPositionRad);
            Logger.recordOutput(logPrefix + "SetpointVelocityRadPerSec", 0.0);
            return;
        }

        TurretTargetSolution targetSolution =
                solveTargetState(
                        side,
                        state,
                        targetFieldPosition,
                        currentPositionRad,
                        timestampSec,
                        detailedLoggingThisLoop);

        double positionErrorRad = targetSolution.mechanismGoalRad() - currentPositionRad;
        boolean deadzoneHoldActive = shouldHoldInDeadzone(state, positionErrorRad);

        if (deadzoneHoldActive) {
            turret.holdPosition(currentPositionRad);
            state.mechanismGoalRad = currentPositionRad;
        } else {
            // Motion profiling is fully handled onboard by Talon Motion Magic Expo.
            turret.setPosition(
                    targetSolution.mechanismGoalRad(),
                    targetSolution.robotRelativeVelocityRadPerSec(),
                    0.0);
            state.mechanismGoalRad = targetSolution.mechanismGoalRad();
        }

        // Set hood and flywheel based on distance (ShootingUnit handles idle ducking internally)
        unit.setDistanceSetpoint(targetSolution.lookaheadDistanceMeters());

        // Log turret targeting telemetry (preserve compatibility keys).
        String logPrefix = "Shooter/" + side.logPrefix + "/Turret/";
        Logger.recordOutput(
                logPrefix + "FieldRelativeGoalRad", targetSolution.fieldRelativeAngleRad());
        Logger.recordOutput(
                logPrefix + "FieldRelativeGoalDeg",
                Math.toDegrees(targetSolution.fieldRelativeAngleRad()));
        Logger.recordOutput(
                logPrefix + "FieldRelativeGoalVelocityRadPerSec",
                targetSolution.fieldRelativeVelocityRadPerSec());
        Logger.recordOutput(
                logPrefix + "RobotRelativeGoalVelocityRadPerSec",
                targetSolution.robotRelativeVelocityRadPerSec());
        Logger.recordOutput(
                logPrefix + "SolvedRobotRelativeGoalVelocityRadPerSec",
                targetSolution.solvedRobotRelativeVelocityRadPerSec());
        Logger.recordOutput(
                logPrefix + "RawRobotRelativeGoalRad", targetSolution.rawRobotRelativeGoalRad());
        Logger.recordOutput(
                logPrefix + "RawRobotRelativeGoalDeg",
                Math.toDegrees(targetSolution.rawRobotRelativeGoalRad()));
        Logger.recordOutput(
                logPrefix + "SeamLatchedRobotRelativeGoalRad",
                targetSolution.seamLatchedRobotRelativeGoalRad());
        Logger.recordOutput(
                logPrefix + "SeamLatchedRobotRelativeGoalDeg",
                Math.toDegrees(targetSolution.seamLatchedRobotRelativeGoalRad()));
        Logger.recordOutput(
                logPrefix + "NoWrapMechanismGoalDeg",
                Math.toDegrees(targetSolution.noWrapMechanismGoalRad()));
        Logger.recordOutput(
                logPrefix + "WrapOptimizedMechanismGoalDeg",
                Math.toDegrees(targetSolution.wrapOptimizedMechanismGoalRad()));
        Logger.recordOutput(
                logPrefix + "WrapOptimizationEnabled", targetSolution.wrapOptimizationEnabled());
        Logger.recordOutput(
                logPrefix + "UsingWrapOptimizedGoal", targetSolution.usingWrapOptimizedGoal());
        Logger.recordOutput(logPrefix + "MechanismGoalRad", targetSolution.mechanismGoalRad());
        Logger.recordOutput(logPrefix + "SetpointRad", targetSolution.mechanismGoalRad());
        Logger.recordOutput(
                logPrefix + "SetpointVelocityRadPerSec",
                targetSolution.robotRelativeVelocityRadPerSec());
        Logger.recordOutput(logPrefix + "DeadzoneErrorRad", positionErrorRad);
        Logger.recordOutput(logPrefix + "DeadzoneErrorDeg", Math.toDegrees(positionErrorRad));
        Logger.recordOutput(logPrefix + "DeadzoneHoldActive", deadzoneHoldActive);
        Logger.recordOutput(logPrefix + "BlockedByIntake", false);
        Logger.recordOutput(
                logPrefix + "DeadzoneEnterRad", TurretConstants.POSITION_DEADZONE_ENTER_RAD.get());
        Logger.recordOutput(
                logPrefix + "DeadzoneExitRad", TurretConstants.POSITION_DEADZONE_EXIT_RAD.get());
        Logger.recordOutput(
                logPrefix + "LookaheadDistanceMeters", targetSolution.lookaheadDistanceMeters());
        Logger.recordOutput(logPrefix + "LookaheadTOFSec", targetSolution.timeOfFlightSec());

        if (detailedLoggingThisLoop) {
            Logger.recordOutput(
                    logPrefix + "CurrentTurretFieldPose",
                    targetSolution.currentTurretFieldPose() != null
                            ? targetSolution.currentTurretFieldPose()
                            : ZERO_POSE2D);
            Logger.recordOutput(
                    logPrefix + "LookaheadShotPose",
                    targetSolution.lookaheadShotPose() != null
                            ? targetSolution.lookaheadShotPose()
                            : ZERO_POSE2D);
            Logger.recordOutput(
                    logPrefix + "LookaheadIterationShotPoses",
                    targetSolution.lookaheadIterationShotPoses());
        } else {
            Logger.recordOutput(logPrefix + "CurrentTurretFieldPose", ZERO_POSE2D);
            Logger.recordOutput(logPrefix + "LookaheadShotPose", ZERO_POSE2D);
            Logger.recordOutput(logPrefix + "LookaheadIterationShotPoses", EMPTY_POSE_ARRAY);
        }
    }

    private TurretTargetSolution solveTargetState(
            TurretSide side,
            TurretControlState state,
            Translation2d targetFieldPosition,
            double currentTurretPositionRad,
            double timestampSec,
            boolean detailedLoggingThisLoop) {

        Pose2d robotPose =
                robotState.getPredictedFieldToRobot(TurretConstants.PRELAUNCH_LOOKAHEAD_SEC.get());
        ChassisSpeeds robotRelativeSpeeds = robotState.getLatestRobotRelativeChassisSpeed();

        Translation2d turretFieldPosition =
                robotPose
                        .getTranslation()
                        .plus(side.mountingOffset.rotateBy(robotPose.getRotation()));

        Translation2d turretFieldVelocity =
                calculateTurretFieldVelocity(side.mountingOffset, robotPose, robotRelativeSpeeds);

        double targetX = targetFieldPosition.getX();
        double targetY = targetFieldPosition.getY();
        double turretStartX = turretFieldPosition.getX();
        double turretStartY = turretFieldPosition.getY();
        double turretVx = turretFieldVelocity.getX();
        double turretVy = turretFieldVelocity.getY();

        double lookaheadTurretX = turretStartX;
        double lookaheadTurretY = turretStartY;
        double distanceMeters = Math.hypot(targetX - lookaheadTurretX, targetY - lookaheadTurretY);
        double tofSec = ShooterSetpoints.getTimeOfFlightSeconds(distanceMeters);
        Pose2d[] iterationShotPoses =
                detailedLoggingThisLoop
                        ? new Pose2d[TurretConstants.LAUNCH_LOOKAHEAD_ITERATIONS]
                        : EMPTY_POSE_ARRAY;

        for (int i = 0; i < TurretConstants.LAUNCH_LOOKAHEAD_ITERATIONS; i++) {
            lookaheadTurretX = turretStartX + turretVx * tofSec;
            lookaheadTurretY = turretStartY + turretVy * tofSec;
            double dx = targetX - lookaheadTurretX;
            double dy = targetY - lookaheadTurretY;
            distanceMeters = Math.hypot(dx, dy);
            tofSec = ShooterSetpoints.getTimeOfFlightSeconds(distanceMeters);
            if (detailedLoggingThisLoop) {
                iterationShotPoses[i] =
                        new Pose2d(lookaheadTurretX, lookaheadTurretY, new Rotation2d(dx, dy));
            }
        }

        double turretToTargetX = targetX - lookaheadTurretX;
        double turretToTargetY = targetY - lookaheadTurretY;
        double fieldRelativeAngleRad = Math.atan2(turretToTargetY, turretToTargetX);
        double fieldRelativeVelocityRadPerSec =
                calculateAngularVelocityRadPerSec(
                        turretToTargetX, turretToTargetY, -turretVx, -turretVy);

        double rawRobotRelativeAngleRad =
                MathUtil.angleModulus(fieldRelativeAngleRad - robotPose.getRotation().getRadians());
        double seamLatchedRobotRelativeAngleRad =
                applyRearSeamLatching(rawRobotRelativeAngleRad, state);
        double robotRelativeVelocityRadPerSec =
                fieldRelativeVelocityRadPerSec - robotRelativeSpeeds.omegaRadiansPerSecond;

        double reverseLimit = TurretConstants.getReverseSoftLimitRad(side);
        double forwardLimit = TurretConstants.getForwardSoftLimitRad(side);
        double noWrapMechanismGoalRad =
                MathUtil.clamp(seamLatchedRobotRelativeAngleRad, reverseLimit, forwardLimit);

        boolean wrapOptimizationEnabled =
                updateWrapOptimizationEnabled(
                        state, noWrapMechanismGoalRad, currentTurretPositionRad, timestampSec);

        double wrapOptimizedMechanismGoalRad =
                unwrapToSoftLimits(
                        seamLatchedRobotRelativeAngleRad,
                        state.mechanismGoalRad,
                        reverseLimit,
                        forwardLimit);

        boolean usingWrapOptimizedGoal = wrapOptimizationEnabled;
        double mechanismGoalRad =
                usingWrapOptimizedGoal ? wrapOptimizedMechanismGoalRad : noWrapMechanismGoalRad;
        double commandedRobotRelativeVelocityRadPerSec =
                usingWrapOptimizedGoal ? robotRelativeVelocityRadPerSec : 0.0;

        Pose2d currentTurretFieldPose = null;
        Pose2d lookaheadShotPose = null;
        if (detailedLoggingThisLoop) {
            currentTurretFieldPose =
                    new Pose2d(
                            turretStartX,
                            turretStartY,
                            new Rotation2d(targetX - turretStartX, targetY - turretStartY));
            lookaheadShotPose =
                    new Pose2d(
                            lookaheadTurretX,
                            lookaheadTurretY,
                            new Rotation2d(turretToTargetX, turretToTargetY));
        }

        return new TurretTargetSolution(
                mechanismGoalRad,
                commandedRobotRelativeVelocityRadPerSec,
                robotRelativeVelocityRadPerSec,
                distanceMeters,
                tofSec,
                fieldRelativeAngleRad,
                fieldRelativeVelocityRadPerSec,
                rawRobotRelativeAngleRad,
                seamLatchedRobotRelativeAngleRad,
                noWrapMechanismGoalRad,
                wrapOptimizedMechanismGoalRad,
                wrapOptimizationEnabled,
                usingWrapOptimizedGoal,
                currentTurretFieldPose,
                lookaheadShotPose,
                iterationShotPoses);
    }

    private double applyRearSeamLatching(
            double wrappedRobotRelativeAngleRad, TurretControlState state) {
        double seamLatchBoundary = Math.PI - TurretConstants.REAR_SEAM_LATCH_BAND_RAD;
        if (Math.abs(wrappedRobotRelativeAngleRad) >= seamLatchBoundary) {
            return Math.copySign(Math.abs(wrappedRobotRelativeAngleRad), state.rearSeamSign);
        }

        if (Math.abs(wrappedRobotRelativeAngleRad) > 1e-6) {
            state.rearSeamSign = wrappedRobotRelativeAngleRad >= 0.0 ? 1 : -1;
        }
        return wrappedRobotRelativeAngleRad;
    }

    private boolean shouldHoldInDeadzone(TurretControlState state, double positionErrorRad) {
        double enterThresholdRad = TurretConstants.POSITION_DEADZONE_ENTER_RAD.get();
        double exitThresholdRad =
                Math.max(TurretConstants.POSITION_DEADZONE_EXIT_RAD.get(), enterThresholdRad);
        double thresholdRad = state.deadzoneHoldActive ? exitThresholdRad : enterThresholdRad;
        state.deadzoneHoldActive = Math.abs(positionErrorRad) <= thresholdRad;
        return state.deadzoneHoldActive;
    }

    private boolean updateWrapOptimizationEnabled(
            TurretControlState state,
            double noWrapMechanismGoalRad,
            double currentTurretPositionRad,
            double timestampSec) {
        if (state.wrapOptimizationEnabled) {
            return true;
        }

        boolean delayElapsed =
                (timestampSec - state.wrapOptimizationResetTimestampSec)
                        > TurretConstants.UNWRAP_DELAY_SECONDS;
        boolean atNoWrapGoal =
                Math.abs(noWrapMechanismGoalRad - currentTurretPositionRad)
                        < TurretConstants.UNWRAP_POSITION_THRESHOLD_RAD;

        if (delayElapsed || atNoWrapGoal) {
            state.wrapOptimizationEnabled = true;
        }

        return state.wrapOptimizationEnabled;
    }

    private Translation2d calculateTurretFieldVelocity(
            Translation2d turretOffsetRobotFrame,
            Pose2d robotPose,
            ChassisSpeeds robotRelativeSpeeds) {
        // Velocity of an offset point in robot frame:
        // v_point = v_robot + omega x r  ->  [vx - omega*ry, vy + omega*rx]
        double pointVxRobot =
                robotRelativeSpeeds.vxMetersPerSecond
                        - robotRelativeSpeeds.omegaRadiansPerSecond * turretOffsetRobotFrame.getY();
        double pointVyRobot =
                robotRelativeSpeeds.vyMetersPerSecond
                        + robotRelativeSpeeds.omegaRadiansPerSecond * turretOffsetRobotFrame.getX();

        return new Translation2d(pointVxRobot, pointVyRobot).rotateBy(robotPose.getRotation());
    }

    private double calculateAngularVelocityRadPerSec(
            double targetX, double targetY, double relativeVelocityX, double relativeVelocityY) {
        double r2 = targetX * targetX + targetY * targetY;
        if (r2 < 1e-6) {
            return 0.0;
        }

        double cross = targetX * relativeVelocityY - targetY * relativeVelocityX;
        return cross / r2;
    }

    private double unwrapToSoftLimits(
            double wrappedAngleRad,
            double previousGoalRad,
            double softReverseRad,
            double softForwardRad) {
        final double twoPi = 2.0 * Math.PI;

        int minWrap = (int) Math.floor((softReverseRad - wrappedAngleRad) / twoPi) - 1;
        int maxWrap = (int) Math.ceil((softForwardRad - wrappedAngleRad) / twoPi) + 1;

        double bestCandidate = Double.NaN;
        double bestDistance = Double.POSITIVE_INFINITY;

        for (int wrap = minWrap; wrap <= maxWrap; wrap++) {
            double candidate = wrappedAngleRad + wrap * twoPi;
            if (candidate < softReverseRad || candidate > softForwardRad) {
                continue;
            }
            double distance = Math.abs(candidate - previousGoalRad);
            if (distance < bestDistance) {
                bestDistance = distance;
                bestCandidate = candidate;
            }
        }

        if (!Double.isNaN(bestCandidate)) {
            return bestCandidate;
        }

        // Fallback in the unlikely case that soft limits are invalid.
        return MathUtil.clamp(previousGoalRad, softReverseRad, softForwardRad);
    }

    // ==================== TARGET SETTING ====================

    /**
     * Set the target supplier for dynamic target evaluation. The supplier is called each periodic
     * cycle to get the current target position.
     *
     * @param targetSupplier Supplier that returns field-relative target position
     */
    public void setTargetSupplier(Supplier<Translation2d> targetSupplier) {
        this.targetSupplier = targetSupplier;
        resetWrapOptimizationForAll();
    }

    /**
     * Set turrets to track the alliance hub. Automatically selects the correct hub based on
     * alliance color.
     */
    public void trackHub() {
        setTargetSupplier(this::getHubPosition);
    }

    /**
     * Set turrets to track a specific field position.
     *
     * @param targetSupplier Supplier returning the field-relative position to track
     */
    public void trackTarget(Supplier<Translation2d> targetSupplier) {
        setTargetSupplier(targetSupplier);
    }

    /**
     * Set turrets to a fixed field position (non-dynamic).
     *
     * @param fieldPosition The field-relative position to track
     */
    public void trackPosition(Translation2d fieldPosition) {
        setTargetSupplier(() -> fieldPosition);
    }

    /** Stop tracking and hold current position. */
    public void stopTracking() {
        this.targetSupplier = null;
        resetWrapOptimizationForAll();
    }

    private void resetWrapOptimizationForAll() {
        double timestampSec = Timer.getFPGATimestamp();
        leftState.resetTransientModes(timestampSec);
        rightState.resetTransientModes(timestampSec);
    }

    /**
     * Get the hub position based on alliance color.
     *
     * @return Field-relative hub position
     */
    private Translation2d getHubPosition() {
        if (robotState.isRedAlliance()) {
            return FieldConstants.Hub.oppTopCenterPoint.toTranslation2d();
        } else {
            return FieldConstants.Hub.topCenterPoint.toTranslation2d();
        }
    }

    /**
     * Set turrets to track the alliance corner for ferry shots. Automatically selects the correct
     * corner based on alliance color.
     */
    public void trackAllianceCorner() {
        setTargetSupplier(this::getAllianceCornerPosition);
    }

    /**
     * Get the nearest alliance corner position based on alliance color and robot position.
     *
     * @return Field-relative alliance corner position closest to the robot
     */
    private Translation2d getAllianceCornerPosition() {
        Translation2d robotPos = robotState.getLatestFieldToRobot().getValue().getTranslation();
        Translation2d cornerA;
        Translation2d cornerB;
        if (robotState.isRedAlliance()) {
            cornerA = FieldConstants.AllianceCorner.redLeft;
            cornerB = FieldConstants.AllianceCorner.redRight;
        } else {
            cornerA = FieldConstants.AllianceCorner.blueLeft;
            cornerB = FieldConstants.AllianceCorner.blueRight;
        }
        double distA = robotPos.getDistance(cornerA);
        double distB = robotPos.getDistance(cornerB);
        return distA <= distB ? cornerA : cornerB;
    }

    // ==================== SHOOTING CONTROL ====================

    /**
     * Enable or disable flywheel spinning on both shooting units. When disabled, turrets and hoods
     * continue tracking but flywheels are stopped.
     *
     * @param enabled True to spin up flywheels at the distance-interpolated velocity
     */
    public void setShootingEnabled(boolean enabled) {
        shootingEnabled = enabled;
        leftUnit.setShootingEnabled(enabled);
        rightUnit.setShootingEnabled(enabled);
    }

    /**
     * Force both hoods to their lowest angle, overriding all aiming. Used as an operator emergency
     * override.
     *
     * @param force True to force minimum hood angle on both units
     */
    public void setForceLowestHood(boolean force) {
        leftUnit.setForceLowestHood(force);
        rightUnit.setForceLowestHood(force);
    }

    /**
     * Activate or deactivate the full-field ferry override on both shooting units. While active,
     * each hood is forced to its maximum angle and each flywheel runs at the configured ferry RPM,
     * regardless of distance-based interpolation or tuning mode. The forceLowestHood emergency
     * override and the idle duck (when shooting is disabled) still take precedence.
     *
     * <p>This affects only the hood and flywheel — turret aiming continues to track whatever target
     * is currently set via {@link #trackHub()}, {@link #trackAllianceCorner()}, etc.
     *
     * @param active True to enable the full-field ferry override on both units
     */
    public void setFullFieldFerryActive(boolean active) {
        leftUnit.setFullFieldFerryActive(active);
        rightUnit.setFullFieldFerryActive(active);
        Logger.recordOutput("Shooter/Manager/FullFieldFerryActive", active);
    }

    /**
     * @return True if the full-field ferry override is currently active on both units.
     */
    public boolean isFullFieldFerryActive() {
        return leftUnit.isFullFieldFerryActive() && rightUnit.isFullFieldFerryActive();
    }

    /**
     * Check if both shooting units are ready to shoot (turret on target, hood at setpoint, flywheel
     * at velocity).
     *
     * @return True if both units report ready
     */
    public boolean isReadyToShoot() {
        return leftUnit.isReadyToShoot() && rightUnit.isReadyToShoot();
    }

    /**
     * Check if the left shooting unit is ready to shoot (turret on target, hood at setpoint,
     * flywheel at velocity).
     *
     * @return True if the left unit reports ready
     */
    public boolean isLeftReadyToShoot() {
        return leftUnit.isReadyToShoot();
    }

    /**
     * Check if the right shooting unit is ready to shoot (turret on target, hood at setpoint,
     * flywheel at velocity).
     *
     * @return True if the right unit reports ready
     */
    public boolean isRightReadyToShoot() {
        return rightUnit.isReadyToShoot();
    }

    /**
     * Check if both turrets are at their targets.
     *
     * @return True if both turrets are at target
     */
    public boolean areBothAtTarget() {
        return leftUnit.getTurret().isAtTarget() && rightUnit.getTurret().isAtTarget();
    }

    /**
     * Get the left shooting unit.
     *
     * @return The left unit instance
     */
    public ShootingUnit getLeftUnit() {
        return leftUnit;
    }

    /**
     * Get the right shooting unit.
     *
     * @return The right unit instance
     */
    public ShootingUnit getRightUnit() {
        return rightUnit;
    }

    /**
     * Creates and returns the default command for the turret manager. The default behavior is to
     * continuously track the hub with both turrets.
     *
     * @return Command that tracks the hub with both turrets
     */
    public Command createDefaultCommand() {
        return runOnce(this::trackHub).andThen(run(() -> {})).withName("TurretManager Track Hub");
    }

    /**
     * Creates a command that stops target tracking and holds both turrets at their side-specific
     * zero position. When the command ends, the default command resumes hub tracking so shooting
     * works normally.
     *
     * @return Command that zeros both turrets
     */
    public Command createZeroTurretsCommand() {
        return runOnce(this::stopTracking)
                .andThen(
                        run(
                                () -> {
                                    leftUnit.getTurret().setPosition(Math.PI);
                                    rightUnit.getTurret().setPosition(Math.PI);
                                }))
                .withName("TurretManager Zero Turrets");
    }

    /**
     * Creates a command that stops target tracking and drives both turrets to their side-specific
     * aim zero offset positions (Left: +90°, Right: -90°). When the command ends, the default
     * command resumes hub tracking.
     *
     * @return Command that drives both turrets to their aim zero offset positions
     */
    public Command createZeroOffsetTurretsCommand() {
        return runOnce(this::stopTracking)
                .andThen(
                        run(
                                () -> {
                                    leftUnit.getTurret()
                                            .setPosition(TurretSide.LEFT.aimZeroOffsetRad);
                                    rightUnit
                                            .getTurret()
                                            .setPosition(TurretSide.RIGHT.aimZeroOffsetRad);
                                }))
                .withName("TurretManager Zero Offset Turrets");
    }
}
