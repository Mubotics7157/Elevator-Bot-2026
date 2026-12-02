package frc.robot.auto;

import choreo.Choreo;
import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import com.team254.lib.pathplanner.util.FlippingUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants;
import frc.robot.RobotState;
import frc.robot.subsystems.drive.DriveSubsystem;
import java.io.File;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.Logger;

/**
 * Utility class for autonomous path loading and management, following Team 254's architecture. Uses
 * ChoreoLib directly for trajectory following.
 */
public class AutoUtil {

    // ==================== Modular Auto Enums ====================

    /**
     * Starting side for modular autonomous routines. The robot starts in one of the two trenches on
     * the alliance side of the field. Starting pose is sampled from the first point of the Choreo
     * trajectory.
     */
    public enum StartSide {
        /**
         * Left trench starting position (high-Y side of field, near field wall at Y = fieldWidth)
         */
        LEFT_TRENCH("Left Trench", "CenterRush_LEFT_TRENCH"),

        /** Right trench starting position (low-Y side of field, near field wall at Y = 0) */
        RIGHT_TRENCH("Right Trench", "CenterRush_RIGHT_TRENCH"),

        /** Middle starting position (center of alliance wall, preload auto only) */
        MIDDLE("Middle", "CenterRush_MIDDLE");

        private final String displayName;
        private final String basePathName;

        StartSide(String displayName, String basePathName) {
            this.displayName = displayName;
            this.basePathName = basePathName;
        }

        public String getDisplayName() {
            return displayName;
        }

        /**
         * Get the starting pose by sampling the first point of the Choreo trajectory.
         *
         * @param isRed whether we are on red alliance
         * @return the starting pose from the trajectory's initial point
         */
        public Pose2d getPose(boolean isRed) {
            // Load the trajectory to get its initial pose
            Trajectory<SwerveSample> trajectory = getChoreoTrajectory(isRed, basePathName);
            if (trajectory != null) {
                Optional<Pose2d> initialPose = trajectory.getInitialPose(false);
                if (initialPose.isPresent()) {
                    Logger.recordOutput(
                            "Auto/StartSide/" + name() + "/InitialPose", initialPose.get());
                    return initialPose.get();
                }
            }

            // Fallback: try the preload rush path (e.g. for MIDDLE which has no center rush)
            String preloadPath = getPreloadRushPathName();
            Trajectory<SwerveSample> preloadTrajectory = getChoreoTrajectory(isRed, preloadPath);
            if (preloadTrajectory != null) {
                Optional<Pose2d> initialPose = preloadTrajectory.getInitialPose(false);
                if (initialPose.isPresent()) {
                    Logger.recordOutput(
                            "Auto/StartSide/" + name() + "/InitialPose", initialPose.get());
                    return initialPose.get();
                }
            }

            // Fallback: log error and return origin
            DriverStation.reportError(
                    "Failed to get initial pose from trajectory: " + basePathName, false);
            Logger.recordOutput("Auto/StartSide/" + name() + "/FallbackUsed", true);
            return new Pose2d();
        }

        public String getCenterRushPathName() {
            return basePathName;
        }

        public String getCenterReturnPathName() {
            return basePathName.replace("Rush", "Return");
        }

        public String getCenterRush2PathName() {
            return basePathName.replace("CenterRush", "CenterRush2");
        }

        public String getCenterReturn2PathName() {
            return basePathName.replace("CenterRush", "CenterReturn2");
        }

        public String getDepotRushPathName() {
            return basePathName.replace("CenterRush", "DepotRush");
        }

        public String getDepotReturnPathName() {
            return basePathName.replace("CenterRush", "DepotRushReturn");
        }

        public String getPreloadRushPathName() {
            return basePathName.replace("CenterRush", "PreloadRush");
        }
    }

    /** Intake location for modular autonomous routines. */
    public enum IntakeLocation {
        DEPOT("Depot", false),
        OUTPOST("Outpost", false),
        CENTER("Center", true),
        PRELOAD("Preload", true),
        DO_NOTHING("Do Nothing", false);

        private final String displayName;
        private final boolean usesChoreo;

        IntakeLocation(String displayName, boolean usesChoreo) {
            this.displayName = displayName;
            this.usesChoreo = usesChoreo;
        }

        public String getDisplayName() {
            return displayName;
        }

        public boolean usesChoreo() {
            return usesChoreo;
        }

        public frc.robot.lib.rebuilt.FieldLocation getFieldLocation() {
            return switch (this) {
                case DEPOT -> frc.robot.lib.rebuilt.FieldLocation.DEPOT;
                case OUTPOST -> frc.robot.lib.rebuilt.FieldLocation.OUTPOST;
                case CENTER, PRELOAD, DO_NOTHING -> null;
            };
        }
    }

    /** Shooting position for modular autonomous routines. */
    public enum AutoShootPosition {
        SHOOT_IN_PLACE("Shoot In Place", null),
        NEAR("Near Hub", frc.robot.lib.rebuilt.FieldLocation.SHOOTING_NEAR),
        FAR("Far Hub", frc.robot.lib.rebuilt.FieldLocation.SHOOTING_FAR),
        LEFT("Left Hub", frc.robot.lib.rebuilt.FieldLocation.SHOOTING_LEFT),
        RIGHT("Right Hub", frc.robot.lib.rebuilt.FieldLocation.SHOOTING_RIGHT);

        private final String displayName;
        private final frc.robot.lib.rebuilt.FieldLocation fieldLocation;

        AutoShootPosition(String displayName, frc.robot.lib.rebuilt.FieldLocation fieldLocation) {
            this.displayName = displayName;
            this.fieldLocation = fieldLocation;
        }

        public String getDisplayName() {
            return displayName;
        }

        public frc.robot.lib.rebuilt.FieldLocation getFieldLocation() {
            return fieldLocation;
        }

        public boolean requiresDriving() {
            return fieldLocation != null;
        }
    }

    // ==================== Choreo Trajectory Cache ====================

    private static final Map<String, Trajectory<SwerveSample>> choreoTrajectoryCache =
            new HashMap<>();

    /**
     * Get a Choreo trajectory by name, with alliance flipping support. Following Team 254's
     * pattern.
     *
     * @param isRedAlliance whether we are on red alliance
     * @param pathName the trajectory name (without .traj extension)
     * @return the Choreo trajectory, flipped if red alliance
     */
    public static Trajectory<SwerveSample> getChoreoTrajectory(
            boolean isRedAlliance, String pathName) {
        // Check cache first
        String cacheKey = pathName + (isRedAlliance ? "_red" : "_blue");
        if (choreoTrajectoryCache.containsKey(cacheKey)) {
            return choreoTrajectoryCache.get(cacheKey);
        }

        // Load from Choreo
        Optional<Trajectory<SwerveSample>> trajectory = Choreo.loadTrajectory(pathName);
        if (trajectory.isEmpty()) {
            DriverStation.reportError("NULL CHOREO TRAJECTORY: " + pathName, true);
            Logger.recordOutput("Auto/ChoreoError", "Failed to load: " + pathName);
            return null;
        }

        Trajectory<SwerveSample> traj = trajectory.get();

        // Flip for red alliance
        if (isRedAlliance) {
            traj = traj.flipped();
        }

        // Cache and return
        choreoTrajectoryCache.put(cacheKey, traj);
        Logger.recordOutput("Auto/LoadedChoreoTrajectory", pathName);
        return traj;
    }

    /**
     * Preload a Choreo trajectory for both alliances during warmup. Call this during disabled
     * period to avoid loading delays during auto.
     *
     * @param pathName the trajectory name (without .traj extension)
     */
    public static void loadChoreoTrajectory(String pathName) {
        // Preload for both alliances
        getChoreoTrajectory(false, pathName);
        getChoreoTrajectory(true, pathName);
        Logger.recordOutput("Auto/PreloadedTrajectory", pathName);
    }

    /**
     * Create a swerve command to follow a Choreo trajectory. Following Team 254's pattern using
     * manual PID-based trajectory following with trajectory.sampleAt().
     *
     * @param drive the drive subsystem
     * @param robotState the robot state
     * @param trajectory the Choreo trajectory to follow
     * @return command to follow the trajectory
     */
    public static Command getChoreoSwerveCommandFromTrajectory(
            DriveSubsystem drive, RobotState robotState, Trajectory<SwerveSample> trajectory) {

        if (trajectory == null) {
            Logger.recordOutput("Auto/ChoreoError", "Null trajectory passed to swerve command");
            return Commands.none();
        }

        // Create PID controllers for trajectory following
        PIDController xController =
                new PIDController(Constants.AutoConstants.kPXController, 0.0, 0.0);
        PIDController yController =
                new PIDController(Constants.AutoConstants.kPYController, 0.0, 0.0);
        PIDController thetaController =
                new PIDController(Constants.AutoConstants.kPThetaController, 0.0, 0.0);
        thetaController.enableContinuousInput(-Math.PI, Math.PI);

        // Create trajectory following command using Team 254's pattern
        return Commands.sequence(
                        Commands.runOnce(
                                () -> {
                                    xController.reset();
                                    yController.reset();
                                    thetaController.reset();
                                }),
                        new ChoreoTrajectoryFollowCommand(
                                drive,
                                robotState,
                                trajectory,
                                xController,
                                yController,
                                thetaController))
                .withName("ChoreoSwerve_" + trajectory.name());
    }

    /**
     * Internal command for following a Choreo trajectory using PID control. Based on Team 254's
     * architecture with sampleAt(). Finishes when the robot reaches the final pose.
     */
    private static class ChoreoTrajectoryFollowCommand extends Command {
        // Tolerances for determining when the robot has reached the final pose
        private static final double POSITION_TOLERANCE_METERS = 0.05; // 5 cm
        private static final double ROTATION_TOLERANCE_RADIANS = Math.toRadians(3.0); // 3 degrees

        private final DriveSubsystem drive;
        private final RobotState robotState;
        private final Trajectory<SwerveSample> trajectory;
        private final PIDController xController;
        private final PIDController yController;
        private final PIDController thetaController;
        private final edu.wpi.first.wpilibj.Timer timer = new edu.wpi.first.wpilibj.Timer();

        private Pose2d finalPose;
        private boolean trajectoryTimeElapsed = false;

        public ChoreoTrajectoryFollowCommand(
                DriveSubsystem drive,
                RobotState robotState,
                Trajectory<SwerveSample> trajectory,
                PIDController xController,
                PIDController yController,
                PIDController thetaController) {
            this.drive = drive;
            this.robotState = robotState;
            this.trajectory = trajectory;
            this.xController = xController;
            this.yController = yController;
            this.thetaController = thetaController;
            addRequirements(drive);
        }

        @Override
        public void initialize() {
            timer.restart();
            trajectoryTimeElapsed = false;

            // Get final pose for end condition checking
            Optional<Pose2d> finalPoseOpt = trajectory.getFinalPose(false);
            finalPose = finalPoseOpt.orElse(new Pose2d());

            Logger.recordOutput("Auto/TrajectoryStarted", trajectory.name());
            Logger.recordOutput("Auto/TrajectoryFinalPose", finalPose);
        }

        @Override
        public void execute() {
            double currentTime = timer.get();
            double totalTime = trajectory.getTotalTime();
            Pose2d currentPose = robotState.getLatestFieldToRobot().getValue();

            // Check if we've passed the trajectory time
            if (currentTime >= totalTime) {
                trajectoryTimeElapsed = true;
            }

            // Sample trajectory at current time, clamped to total time
            double sampleTime = Math.min(currentTime, totalTime);
            Optional<SwerveSample> sampleOpt = trajectory.sampleAt(sampleTime, false);
            if (sampleOpt.isEmpty()) {
                drive.runVelocity(new ChassisSpeeds());
                return;
            }

            SwerveSample sample = sampleOpt.get();
            Pose2d targetPose = sample.getPose();

            // Calculate feedback corrections
            double xFeedback = xController.calculate(currentPose.getX(), targetPose.getX());
            double yFeedback = yController.calculate(currentPose.getY(), targetPose.getY());
            double thetaFeedback =
                    thetaController.calculate(
                            currentPose.getRotation().getRadians(),
                            targetPose.getRotation().getRadians());

            // Combine feedforward from trajectory with feedback
            // After trajectory time elapses, only use feedback (no feedforward)
            ChassisSpeeds fieldRelativeSpeeds;
            if (trajectoryTimeElapsed) {
                fieldRelativeSpeeds = new ChassisSpeeds(xFeedback, yFeedback, thetaFeedback);
            } else {
                fieldRelativeSpeeds =
                        new ChassisSpeeds(
                                sample.vx + xFeedback,
                                sample.vy + yFeedback,
                                sample.omega + thetaFeedback);
            }

            // Convert to robot-relative and send to drive
            ChassisSpeeds robotRelativeSpeeds =
                    ChassisSpeeds.fromFieldRelativeSpeeds(
                            fieldRelativeSpeeds, currentPose.getRotation());
            drive.runVelocity(robotRelativeSpeeds);

            // Log for debugging
            Logger.recordOutput("Auto/FollowingPose", currentPose);
            Logger.recordOutput("Auto/TargetPose", targetPose);
            Logger.recordOutput("Auto/TrajectoryTime", currentTime);
            Logger.recordOutput("Auto/TrajectoryTimeElapsed", trajectoryTimeElapsed);
        }

        @Override
        public void end(boolean interrupted) {
            timer.stop();
            drive.runVelocity(new ChassisSpeeds());
            Logger.recordOutput("Auto/TrajectoryEnded", trajectory.name());
            Logger.recordOutput("Auto/TrajectoryInterrupted", interrupted);
        }

        @Override
        public boolean isFinished() {
            // Must have at least passed the trajectory time before checking position
            if (!trajectoryTimeElapsed) {
                return false;
            }

            // Check if robot has reached the final pose
            Pose2d currentPose = robotState.getLatestFieldToRobot().getValue();
            double positionError =
                    currentPose.getTranslation().getDistance(finalPose.getTranslation());
            double rotationError =
                    Math.abs(
                            currentPose.getRotation().getRadians()
                                    - finalPose.getRotation().getRadians());
            // Normalize rotation error to [-pi, pi]
            while (rotationError > Math.PI) {
                rotationError -= 2 * Math.PI;
            }
            rotationError = Math.abs(rotationError);

            boolean atPosition = positionError < POSITION_TOLERANCE_METERS;
            boolean atRotation = rotationError < ROTATION_TOLERANCE_RADIANS;

            Logger.recordOutput("Auto/PositionError", positionError);
            Logger.recordOutput("Auto/RotationError", Math.toDegrees(rotationError));
            Logger.recordOutput("Auto/AtFinalPose", atPosition && atRotation);

            return atPosition && atRotation;
        }
    }

    /**
     * Build a command to follow a Choreo path by name.
     *
     * @param drive the drive subsystem
     * @param robotState the robot state
     * @param pathName the trajectory name
     * @param isRedAlliance supplier for alliance color
     * @return command to follow the path
     */
    public static Command followChoreoPath(
            DriveSubsystem drive,
            RobotState robotState,
            String pathName,
            BooleanSupplier isRedAlliance) {

        return Commands.sequence(
                Commands.runOnce(
                        () -> {
                            Logger.recordOutput("Auto/StartingPath", pathName);
                            Logger.recordOutput("Auto/IsRedAlliance", isRedAlliance.getAsBoolean());
                        }),
                Commands.defer(
                        () -> {
                            Trajectory<SwerveSample> traj =
                                    getChoreoTrajectory(isRedAlliance.getAsBoolean(), pathName);
                            if (traj == null) {
                                Logger.recordOutput(
                                        "Auto/PathError", "Failed to load: " + pathName);
                                return Commands.none();
                            }
                            Logger.recordOutput("Auto/TrajectoryDuration", traj.getTotalTime());
                            return getChoreoSwerveCommandFromTrajectory(drive, robotState, traj);
                        },
                        java.util.Set.of(drive)),
                Commands.runOnce(() -> Logger.recordOutput("Auto/FinishedPath", pathName)));
    }

    /**
     * Check if a trajectory file exists.
     *
     * @param trajectoryName the trajectory name
     * @return true if the file exists
     */
    public static boolean trajectoryExists(String trajectoryName) {
        File choreoDir = new File(Filesystem.getDeployDirectory(), "choreo");
        File trajFile = new File(choreoDir, trajectoryName + ".traj");
        boolean exists = trajFile.exists();
        Logger.recordOutput("Auto/TrajectoryCheck/" + trajectoryName, exists);
        return exists;
    }

    // ==================== Alliance Flipping Utilities ====================

    public static Translation2d flipTranslation(Translation2d translation, boolean isRed) {
        return isRed ? FlippingUtil.flipFieldPosition(translation) : translation;
    }

    public static Pose2d flipPose(Pose2d pose, boolean isRed) {
        return isRed ? FlippingUtil.flipFieldPose(pose) : pose;
    }

    // ==================== Region Checking ====================

    public static boolean withinRegion(
            Translation2d position, Translation2d bottomLeft, Translation2d topRight) {
        return position.getX() >= bottomLeft.getX()
                && position.getX() <= topRight.getX()
                && position.getY() >= bottomLeft.getY()
                && position.getY() <= topRight.getY();
    }

    // ==================== Trajectory Validation ====================

    public static boolean validateTrajectories(List<String> trajectoryNames) {
        File choreoDir = new File(Filesystem.getDeployDirectory(), "choreo");

        for (String name : trajectoryNames) {
            String baseName = name.contains(".") ? name.substring(0, name.lastIndexOf('.')) : name;
            File trajFile = new File(choreoDir, baseName + ".traj");

            if (!trajFile.exists()) {
                DriverStation.reportWarning(
                        "Missing trajectory file: " + baseName + ".traj", false);
                return false;
            }
        }
        return true;
    }

    public static List<String> getAllChoreoTrajectoryNames() {
        List<String> names = new ArrayList<>();
        File choreoDir = new File(Filesystem.getDeployDirectory(), "choreo");

        if (choreoDir.exists() && choreoDir.isDirectory()) {
            File[] files = choreoDir.listFiles();
            if (files != null) {
                for (File file : files) {
                    if (file.isFile() && file.getName().endsWith(".traj")) {
                        names.add(file.getName().replace(".traj", ""));
                    }
                }
            }
        }

        return names;
    }

    /** Clear the trajectory cache. */
    public static void clearCache() {
        choreoTrajectoryCache.clear();
        Logger.recordOutput("Auto/CacheCleared", true);
    }
}
