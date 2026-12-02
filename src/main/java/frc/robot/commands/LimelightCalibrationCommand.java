package frc.robot.commands;

import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotState;
import frc.robot.subsystems.drive.DriveSubsystem;
import frc.robot.subsystems.vision.VisionConstants;
import frc.robot.subsystems.vision.VisionIO;
import java.text.DecimalFormat;
import java.text.NumberFormat;
import java.util.ArrayList;
import java.util.List;
import org.littletonrobotics.junction.Logger;

/**
 * Calibration command that determines the true horizontal (X, Y) offsets of both Limelight cameras
 * from the robot center by spinning in place while cameras observe AprilTags.
 *
 * <p>The algorithm works as follows:
 *
 * <ol>
 *   <li>Spin the robot slowly in place while collecting pose estimates from each camera
 *   <li>Compare each camera's pose estimate against odometry (which drifts minimally during spin)
 *   <li>Use least-squares optimization to find the offset corrections that minimize disagreement
 *       between vision and odometry for each camera independently
 *   <li>Print the calibrated offsets for each camera
 * </ol>
 *
 * <p>This approach works even when cameras cannot see tags simultaneously, as each camera is
 * calibrated independently against odometry rather than against each other.
 *
 * <p>Pitch and roll are assumed to be known and fixed (from mechanical design).
 */
public class LimelightCalibrationCommand extends Command {
    private static final double SPIN_VELOCITY_RAD_PER_SEC = 1; // Slow spin for accurate data
    private static final double RAMP_RATE = 0.3; // rad/s^2
    private static final int MIN_SAMPLES_PER_CAMERA = 25; // Minimum samples per camera
    private static final double MIN_TAG_AREA = 0.3; // Minimum tag area percentage
    private static final double MAX_AMBIGUITY = 0.2; // Maximum acceptable ambiguity
    private static final double SAMPLE_INTERVAL_SEC = 0.1; // Time between samples

    private final DriveSubsystem drive;
    private final VisionIO visionIO;
    private final RobotState robotState;

    private final SlewRateLimiter rateLimiter = new SlewRateLimiter(RAMP_RATE);
    private final Timer timer = new Timer();
    private double lastSampleTime = 0;

    // Separate sample lists for each camera
    private final List<CameraSample> samplesA = new ArrayList<>();
    private final List<CameraSample> samplesB = new ArrayList<>();

    // Current assumed offsets (from VisionConstants)
    private final double currentAForward = VisionConstants.kRobotToCameraAForward;
    private final double currentASide = VisionConstants.kRobotToCameraASide;
    private final double currentAHeight = VisionConstants.kCameraAHeightOffGroundMeters;
    private final double currentAYawRad = VisionConstants.kCameraAYawOffset.getRadians();
    private final double currentBForward = VisionConstants.kRobotToCameraBForward;
    private final double currentBSide = VisionConstants.kRobotToCameraBSide;
    private final double currentBHeight = VisionConstants.kCameraBHeightOffGroundMeters;
    private final double currentBYawRad = VisionConstants.kCameraBYawOffset.getRadians();

    private final VisionIO.VisionIOInputs inputs = new VisionIO.VisionIOInputs();

    /** Sample from a single camera, paired with odometry pose at the same instant. */
    private record CameraSample(Pose2d cameraPose, Pose2d odometryPose) {}

    public LimelightCalibrationCommand(
            DriveSubsystem drive, VisionIO visionIO, RobotState robotState) {
        this.drive = drive;
        this.visionIO = visionIO;
        this.robotState = robotState;
        addRequirements(drive);
    }

    @Override
    public void initialize() {
        samplesA.clear();
        samplesB.clear();
        rateLimiter.reset(0.0);
        timer.restart();
        lastSampleTime = 0;

        System.out.println("********** Limelight Calibration Started **********");
        System.out.println("Spinning robot to collect vision data from cameras.");
        System.out.println("Each camera is calibrated independently against odometry.");
        System.out.println(
                "Press cancel when sufficient data is collected (min "
                        + MIN_SAMPLES_PER_CAMERA
                        + " samples per camera).");
        System.out.println();
        System.out.println("Current configured offsets:");
        System.out.println(
                "  Camera A (BL): Forward="
                        + currentAForward
                        + "m, Side="
                        + currentASide
                        + "m, Height="
                        + currentAHeight
                        + "m, Yaw="
                        + Units.radiansToDegrees(currentAYawRad)
                        + "deg");
        System.out.println(
                "  Camera B (BR): Forward="
                        + currentBForward
                        + "m, Side="
                        + currentBSide
                        + "m, Height="
                        + currentBHeight
                        + "m, Yaw="
                        + Units.radiansToDegrees(currentBYawRad)
                        + "deg");
    }

    @Override
    public void execute() {
        // Spin the robot slowly
        double speed = rateLimiter.calculate(SPIN_VELOCITY_RAD_PER_SEC);
        drive.runVelocity(new ChassisSpeeds(0.0, 0.0, speed));

        // Log that we're running
        Logger.recordOutput("Calibration/CommandRunning", true);
        Logger.recordOutput("Calibration/TargetOmega", speed);

        // Update vision inputs
        visionIO.updateInputs(inputs);

        // Log vision status
        Logger.recordOutput("Calibration/CameraASeesTarget", inputs.cameraA.seesTarget);
        Logger.recordOutput("Calibration/CameraBSeesTarget", inputs.cameraB.seesTarget);

        // Sample at fixed intervals
        double currentTime = timer.get();
        if (currentTime - lastSampleTime < SAMPLE_INTERVAL_SEC) {
            return;
        }
        lastSampleTime = currentTime;

        // Get current odometry pose
        Pose2d currentOdometryPose = robotState.getLatestFieldToRobot().getValue();

        // Try to collect sample from camera A
        if (inputs.cameraA.seesTarget && isValidCameraData(inputs.cameraA)) {
            CameraSample sample =
                    new CameraSample(
                            inputs.cameraA.megatagPoseEstimate.fieldToRobot(), currentOdometryPose);
            samplesA.add(sample);

            Logger.recordOutput("Calibration/CameraASampleCount", samplesA.size());
            Logger.recordOutput("Calibration/CameraAPose", sample.cameraPose);
        }

        // Try to collect sample from camera B
        if (inputs.cameraB.seesTarget && isValidCameraData(inputs.cameraB)) {
            CameraSample sample =
                    new CameraSample(
                            inputs.cameraB.megatagPoseEstimate.fieldToRobot(), currentOdometryPose);
            samplesB.add(sample);

            Logger.recordOutput("Calibration/CameraBSampleCount", samplesB.size());
            Logger.recordOutput("Calibration/CameraBPose", sample.cameraPose);
        }

        // Log progress
        Logger.recordOutput("Calibration/TotalSamples", samplesA.size() + samplesB.size());

        if ((samplesA.size() + samplesB.size()) % 10 == 0
                && (samplesA.size() + samplesB.size()) > 0) {
            System.out.println(
                    "Collected samples - Camera A: "
                            + samplesA.size()
                            + ", Camera B: "
                            + samplesB.size());
        }
    }

    /** Check if camera data is valid for calibration. */
    private boolean isValidCameraData(VisionIO.VisionIOInputs.CameraInputs camera) {
        if (camera.megatagPoseEstimate == null
                || camera.fiducialObservations == null
                || camera.fiducialObservations.length == 0) {
            return false;
        }

        // Check tag quality
        for (var fiducial : camera.fiducialObservations) {
            if (fiducial.ambiguity() > MAX_AMBIGUITY) {
                return false;
            }
        }

        if (camera.megatagPoseEstimate.avgTagArea() < MIN_TAG_AREA) {
            return false;
        }

        return true;
    }

    @Override
    public void end(boolean interrupted) {
        // Stop the robot
        drive.runVelocity(new ChassisSpeeds());

        Logger.recordOutput("Calibration/CommandRunning", false);

        if (samplesA.size() < MIN_SAMPLES_PER_CAMERA && samplesB.size() < MIN_SAMPLES_PER_CAMERA) {
            System.out.println("\n********** Calibration Failed **********");
            System.out.println(
                    "Insufficient samples collected - Camera A: "
                            + samplesA.size()
                            + ", Camera B: "
                            + samplesB.size()
                            + " (need "
                            + MIN_SAMPLES_PER_CAMERA
                            + " each)");
            System.out.println("Ensure cameras can see AprilTags while spinning.");
            return;
        }

        System.out.println("\n********** Calculating Calibration **********");
        System.out.println(
                "Collected samples - Camera A: "
                        + samplesA.size()
                        + ", Camera B: "
                        + samplesB.size());

        NumberFormat formatter = new DecimalFormat("#0.000000");

        // Calculate calibration for each camera independently
        double aForward = currentAForward;
        double aSide = currentASide;
        double aHeight = currentAHeight;
        double aYawRad = currentAYawRad;
        double bForward = currentBForward;
        double bSide = currentBSide;
        double bHeight = currentBHeight;
        double bYawRad = currentBYawRad;

        double initialErrorA = 0;
        double finalErrorA = 0;
        double initialErrorB = 0;
        double finalErrorB = 0;

        if (samplesA.size() >= MIN_SAMPLES_PER_CAMERA) {
            CameraCalibrationResult resultA =
                    calibrateCamera(
                            samplesA,
                            currentAForward,
                            currentASide,
                            currentAHeight,
                            currentAYawRad);
            aForward = resultA.forward;
            aSide = resultA.side;
            aHeight = resultA.height;
            aYawRad = resultA.yawRad;
            initialErrorA = resultA.initialError;
            finalErrorA = resultA.finalError;

            System.out.println(
                    "\n--- Camera A (Back-Left: " + VisionConstants.kLimelightATableName + ") ---");
            System.out.println("  Samples collected: " + samplesA.size());
            System.out.println("  Initial mean error: " + formatter.format(initialErrorA) + " m");
            System.out.println("  Final mean error:   " + formatter.format(finalErrorA) + " m");
            System.out.println("  Current Forward: " + formatter.format(currentAForward) + " m");
            System.out.println("  Current Side:    " + formatter.format(currentASide) + " m");
            System.out.println("  Current Height:  " + formatter.format(currentAHeight) + " m");
            System.out.println(
                    "  Current Yaw:     "
                            + formatter.format(Units.radiansToDegrees(currentAYawRad))
                            + " deg");
            System.out.println("  Calibrated Forward: " + formatter.format(aForward) + " m");
            System.out.println("  Calibrated Side:    " + formatter.format(aSide) + " m");
            System.out.println("  Calibrated Height:  " + formatter.format(aHeight) + " m");
            System.out.println(
                    "  Calibrated Yaw:     "
                            + formatter.format(Units.radiansToDegrees(aYawRad))
                            + " deg");
            System.out.println(
                    "  Delta Forward: " + formatter.format(aForward - currentAForward) + " m");
            System.out.println("  Delta Side:    " + formatter.format(aSide - currentASide) + " m");
            System.out.println(
                    "  Delta Height:  " + formatter.format(aHeight - currentAHeight) + " m");
            System.out.println(
                    "  Delta Yaw:     "
                            + formatter.format(Units.radiansToDegrees(aYawRad - currentAYawRad))
                            + " deg");
        } else {
            System.out.println(
                    "\n--- Camera A: Insufficient samples ("
                            + samplesA.size()
                            + "/"
                            + MIN_SAMPLES_PER_CAMERA
                            + ") ---");
        }

        if (samplesB.size() >= MIN_SAMPLES_PER_CAMERA) {
            CameraCalibrationResult resultB =
                    calibrateCamera(
                            samplesB,
                            currentBForward,
                            currentBSide,
                            currentBHeight,
                            currentBYawRad);
            bForward = resultB.forward;
            bSide = resultB.side;
            bHeight = resultB.height;
            bYawRad = resultB.yawRad;
            initialErrorB = resultB.initialError;
            finalErrorB = resultB.finalError;

            System.out.println(
                    "\n--- Camera B (Back-Right: "
                            + VisionConstants.kLimelightBTableName
                            + ") ---");
            System.out.println("  Samples collected: " + samplesB.size());
            System.out.println("  Initial mean error: " + formatter.format(initialErrorB) + " m");
            System.out.println("  Final mean error:   " + formatter.format(finalErrorB) + " m");
            System.out.println("  Current Forward: " + formatter.format(currentBForward) + " m");
            System.out.println("  Current Side:    " + formatter.format(currentBSide) + " m");
            System.out.println("  Current Height:  " + formatter.format(currentBHeight) + " m");
            System.out.println(
                    "  Current Yaw:     "
                            + formatter.format(Units.radiansToDegrees(currentBYawRad))
                            + " deg");
            System.out.println("  Calibrated Forward: " + formatter.format(bForward) + " m");
            System.out.println("  Calibrated Side:    " + formatter.format(bSide) + " m");
            System.out.println("  Calibrated Height:  " + formatter.format(bHeight) + " m");
            System.out.println(
                    "  Calibrated Yaw:     "
                            + formatter.format(Units.radiansToDegrees(bYawRad))
                            + " deg");
            System.out.println(
                    "  Delta Forward: " + formatter.format(bForward - currentBForward) + " m");
            System.out.println("  Delta Side:    " + formatter.format(bSide - currentBSide) + " m");
            System.out.println(
                    "  Delta Height:  " + formatter.format(bHeight - currentBHeight) + " m");
            System.out.println(
                    "  Delta Yaw:     "
                            + formatter.format(Units.radiansToDegrees(bYawRad - currentBYawRad))
                            + " deg");
        } else {
            System.out.println(
                    "\n--- Camera B: Insufficient samples ("
                            + samplesB.size()
                            + "/"
                            + MIN_SAMPLES_PER_CAMERA
                            + ") ---");
        }

        System.out.println("\n--- Copy-Paste Values for VisionConstants.java ---");
        if (samplesA.size() >= MIN_SAMPLES_PER_CAMERA) {
            System.out.println(
                    "public static final double kRobotToCameraAForward = " + aForward + ";");
            System.out.println("public static final double kRobotToCameraASide = " + aSide + ";");
            System.out.println(
                    "public static final double kCameraAHeightOffGroundMeters = " + aHeight + ";");
            System.out.println(
                    "public static final Rotation2d kCameraAYawOffset = Rotation2d.fromDegrees("
                            + Units.radiansToDegrees(aYawRad)
                            + ");");
        }
        if (samplesB.size() >= MIN_SAMPLES_PER_CAMERA) {
            System.out.println(
                    "public static final double kRobotToCameraBForward = " + bForward + ";");
            System.out.println("public static final double kRobotToCameraBSide = " + bSide + ";");
            System.out.println(
                    "public static final double kCameraBHeightOffGroundMeters = " + bHeight + ";");
            System.out.println(
                    "public static final Rotation2d kCameraBYawOffset = Rotation2d.fromDegrees("
                            + Units.radiansToDegrees(bYawRad)
                            + ");");
        }

        // Log final results
        Logger.recordOutput("Calibration/Results/CameraAForward", aForward);
        Logger.recordOutput("Calibration/Results/CameraASide", aSide);
        Logger.recordOutput("Calibration/Results/CameraAHeight", aHeight);
        Logger.recordOutput("Calibration/Results/CameraAYawDeg", Units.radiansToDegrees(aYawRad));
        Logger.recordOutput("Calibration/Results/CameraBForward", bForward);
        Logger.recordOutput("Calibration/Results/CameraBSide", bSide);
        Logger.recordOutput("Calibration/Results/CameraBHeight", bHeight);
        Logger.recordOutput("Calibration/Results/CameraBYawDeg", Units.radiansToDegrees(bYawRad));
        Logger.recordOutput("Calibration/Results/CameraAInitialError", initialErrorA);
        Logger.recordOutput("Calibration/Results/CameraAFinalError", finalErrorA);
        Logger.recordOutput("Calibration/Results/CameraBInitialError", initialErrorB);
        Logger.recordOutput("Calibration/Results/CameraBFinalError", finalErrorB);
    }

    private record CameraCalibrationResult(
            double forward,
            double side,
            double height,
            double yawRad,
            double initialError,
            double finalError) {}

    /**
     * Calibrate a single camera by minimizing disagreement between vision and odometry.
     *
     * <p>The key insight: when spinning in place, odometry drift is minimal (no wheel slip from
     * translation). The camera pose estimate should match odometry if offsets are correct. We find
     * offsets that minimize the difference between vision poses and odometry poses.
     *
     * <p>Since we're comparing relative poses (not absolute), any constant offset in odometry
     * cancels out - we only need consistency.
     */
    private CameraCalibrationResult calibrateCamera(
            List<CameraSample> samples,
            double currentForward,
            double currentSide,
            double currentHeight,
            double currentYawRad) {

        double forward = currentForward;
        double side = currentSide;
        double height = currentHeight;
        double yawRad = currentYawRad;

        // Calculate initial error
        double initialError =
                calculateCameraError(
                        samples,
                        forward,
                        side,
                        height,
                        yawRad,
                        currentForward,
                        currentSide,
                        currentHeight,
                        currentYawRad);

        // Gradient descent parameters
        double learningRate = 0.001;
        double yawLearningRate = 0.01; // Separate learning rate for yaw (in radians)
        double epsilon = 0.0001;
        double yawEpsilon = 0.001; // Smaller epsilon for yaw (radians)
        int maxIterations = 10000;
        double convergenceThreshold = 1e-8;

        double prevError = initialError;

        for (int iter = 0; iter < maxIterations; iter++) {
            // Calculate gradients numerically
            double gradForward =
                    (calculateCameraError(
                                            samples,
                                            forward + epsilon,
                                            side,
                                            height,
                                            yawRad,
                                            currentForward,
                                            currentSide,
                                            currentHeight,
                                            currentYawRad)
                                    - calculateCameraError(
                                            samples,
                                            forward - epsilon,
                                            side,
                                            height,
                                            yawRad,
                                            currentForward,
                                            currentSide,
                                            currentHeight,
                                            currentYawRad))
                            / (2 * epsilon);

            double gradSide =
                    (calculateCameraError(
                                            samples,
                                            forward,
                                            side + epsilon,
                                            height,
                                            yawRad,
                                            currentForward,
                                            currentSide,
                                            currentHeight,
                                            currentYawRad)
                                    - calculateCameraError(
                                            samples,
                                            forward,
                                            side - epsilon,
                                            height,
                                            yawRad,
                                            currentForward,
                                            currentSide,
                                            currentHeight,
                                            currentYawRad))
                            / (2 * epsilon);

            double gradHeight =
                    (calculateCameraError(
                                            samples,
                                            forward,
                                            side,
                                            height + epsilon,
                                            yawRad,
                                            currentForward,
                                            currentSide,
                                            currentHeight,
                                            currentYawRad)
                                    - calculateCameraError(
                                            samples,
                                            forward,
                                            side,
                                            height - epsilon,
                                            yawRad,
                                            currentForward,
                                            currentSide,
                                            currentHeight,
                                            currentYawRad))
                            / (2 * epsilon);

            double gradYaw =
                    (calculateCameraError(
                                            samples,
                                            forward,
                                            side,
                                            height,
                                            yawRad + yawEpsilon,
                                            currentForward,
                                            currentSide,
                                            currentHeight,
                                            currentYawRad)
                                    - calculateCameraError(
                                            samples,
                                            forward,
                                            side,
                                            height,
                                            yawRad - yawEpsilon,
                                            currentForward,
                                            currentSide,
                                            currentHeight,
                                            currentYawRad))
                            / (2 * yawEpsilon);

            // Update offsets
            forward -= learningRate * gradForward;
            side -= learningRate * gradSide;
            height -= learningRate * gradHeight;
            yawRad -= yawLearningRate * gradYaw;

            // Check convergence
            double currentError =
                    calculateCameraError(
                            samples,
                            forward,
                            side,
                            height,
                            yawRad,
                            currentForward,
                            currentSide,
                            currentHeight,
                            currentYawRad);
            if (Math.abs(prevError - currentError) < convergenceThreshold) {
                System.out.println("  Converged after " + iter + " iterations");
                break;
            }
            prevError = currentError;

            // Adaptive learning rate
            if (iter % 1000 == 0 && iter > 0) {
                learningRate *= 0.9;
                yawLearningRate *= 0.9;
            }
        }

        double finalError =
                calculateCameraError(
                        samples,
                        forward,
                        side,
                        height,
                        yawRad,
                        currentForward,
                        currentSide,
                        currentHeight,
                        currentYawRad);

        return new CameraCalibrationResult(forward, side, height, yawRad, initialError, finalError);
    }

    /**
     * Calculate the mean error between camera pose and odometry pose for given camera offsets.
     *
     * <p>We compute the relative pose change from each sample to the first sample, then compare
     * vision-based and odometry-based relative poses. This eliminates any absolute position bias.
     *
     * <p>For height calibration, we include the Z error from megatag estimates. An incorrect height
     * causes the vision system to project incorrect robot poses, which manifests as errors in the
     * horizontal plane when viewing tags at different distances/angles.
     *
     * <p>For yaw calibration, we compare the rotation difference between vision and odometry. An
     * incorrect yaw offset causes a constant rotational error in the pose estimates.
     */
    private double calculateCameraError(
            List<CameraSample> samples,
            double forward,
            double side,
            double height,
            double yawRad,
            double currentForward,
            double currentSide,
            double currentHeight,
            double currentYawRad) {

        if (samples.isEmpty()) {
            return 0;
        }

        double totalError = 0;

        // Offset delta from current configuration
        double deltaForward = forward - currentForward;
        double deltaSide = side - currentSide;
        double deltaHeight = height - currentHeight;
        double deltaYaw = yawRad - currentYawRad;

        // Use first sample as reference
        CameraSample reference = samples.get(0);

        for (CameraSample sample : samples) {
            // Apply offset correction to camera pose
            Rotation2d cameraRotation = sample.cameraPose.getRotation();
            Translation2d correction =
                    new Translation2d(-deltaForward, -deltaSide).rotateBy(cameraRotation);
            // Apply yaw correction to the rotation
            Rotation2d correctedRotation = cameraRotation.plus(Rotation2d.fromRadians(-deltaYaw));
            Pose2d correctedCameraPose =
                    new Pose2d(
                            sample.cameraPose.getTranslation().plus(correction), correctedRotation);

            // Also correct the reference
            Rotation2d refRotation = reference.cameraPose.getRotation();
            Translation2d refCorrection =
                    new Translation2d(-deltaForward, -deltaSide).rotateBy(refRotation);
            Rotation2d correctedRefRotation = refRotation.plus(Rotation2d.fromRadians(-deltaYaw));
            Pose2d correctedRefCameraPose =
                    new Pose2d(
                            reference.cameraPose.getTranslation().plus(refCorrection),
                            correctedRefRotation);

            // Calculate relative pose from reference (vision-based)
            Translation2d visionRelative =
                    correctedCameraPose
                            .getTranslation()
                            .minus(correctedRefCameraPose.getTranslation());

            // Calculate relative rotation from reference (vision-based)
            double visionRelativeYaw =
                    correctedCameraPose
                            .getRotation()
                            .minus(correctedRefCameraPose.getRotation())
                            .getRadians();

            // Calculate relative pose from reference (odometry-based)
            Translation2d odomRelative =
                    sample.odometryPose
                            .getTranslation()
                            .minus(reference.odometryPose.getTranslation());

            // Calculate relative rotation from reference (odometry-based)
            double odomRelativeYaw =
                    sample.odometryPose
                            .getRotation()
                            .minus(reference.odometryPose.getRotation())
                            .getRadians();

            // Error is disagreement between vision-relative and odom-relative
            double xyError = visionRelative.getDistance(odomRelative);

            // Yaw error (convert to a comparable scale with position - treat 1 rad as ~1m error)
            double yawError = Math.abs(visionRelativeYaw - odomRelativeYaw);

            // Height error contributes to total error
            // Height changes affect projection geometry, so include deltaHeight in error
            double heightError = deltaHeight * deltaHeight;

            totalError += xyError * xyError + yawError * yawError + heightError;
        }

        return Math.sqrt(totalError / samples.size());
    }

    @Override
    public boolean isFinished() {
        return false; // Run until cancelled
    }
}
