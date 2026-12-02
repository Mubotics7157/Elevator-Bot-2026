package frc.robot.subsystems.drive;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.Mechanism2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismLigament2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;
import frc.robot.lib.util.MathHelpers;
import org.littletonrobotics.junction.Logger;

public class DriveViz {
    private final double MaxSpeed;

    /**
     * Construct a telemetry object, with the specified max speed of the robot
     *
     * @param maxSpeed Maximum speed in meters per second
     */
    private final Field2d field = new Field2d();

    public DriveViz(double maxSpeed) {
        MaxSpeed = maxSpeed;
        SmartDashboard.putData("Field", field);

        // Publish swerve module mechanisms to SmartDashboard
        SmartDashboard.putData("Swerve/FrontLeft", moduleMechanisms[0]);
        SmartDashboard.putData("Swerve/FrontRight", moduleMechanisms[1]);
        SmartDashboard.putData("Swerve/BackLeft", moduleMechanisms[2]);
        SmartDashboard.putData("Swerve/BackRight", moduleMechanisms[3]);
    }

    /* Keep a reference of the last pose to calculate the speeds */
    private Pose2d lastPose = MathHelpers.kPose2dZero;
    private double lastTime = Logger.getTimestamp();

    /* Mechanisms to represent the swerve module states */
    private final Mechanism2d[] moduleMechanisms =
            new Mechanism2d[] {
                new Mechanism2d(1, 1),
                new Mechanism2d(1, 1),
                new Mechanism2d(1, 1),
                new Mechanism2d(1, 1),
            };
    /* A direction and length changing ligament for speed representation */
    private final MechanismLigament2d[] moduleSpeeds =
            new MechanismLigament2d[] {
                moduleMechanisms[0]
                        .getRoot("RootSpeed", 0.5, 0.5)
                        .append(new MechanismLigament2d("Speed", 0.5, 0)),
                moduleMechanisms[1]
                        .getRoot("RootSpeed", 0.5, 0.5)
                        .append(new MechanismLigament2d("Speed", 0.5, 0)),
                moduleMechanisms[2]
                        .getRoot("RootSpeed", 0.5, 0.5)
                        .append(new MechanismLigament2d("Speed", 0.5, 0)),
                moduleMechanisms[3]
                        .getRoot("RootSpeed", 0.5, 0.5)
                        .append(new MechanismLigament2d("Speed", 0.5, 0)),
            };
    /* A direction changing and length constant ligament for module direction */
    private final MechanismLigament2d[] moduleDirections =
            new MechanismLigament2d[] {
                moduleMechanisms[0]
                        .getRoot("RootDirection", 0.5, 0.5)
                        .append(
                                new MechanismLigament2d(
                                        "Direction", 0.1, 0, 0, new Color8Bit(Color.kWhite))),
                moduleMechanisms[1]
                        .getRoot("RootDirection", 0.5, 0.5)
                        .append(
                                new MechanismLigament2d(
                                        "Direction", 0.1, 0, 0, new Color8Bit(Color.kWhite))),
                moduleMechanisms[2]
                        .getRoot("RootDirection", 0.5, 0.5)
                        .append(
                                new MechanismLigament2d(
                                        "Direction", 0.1, 0, 0, new Color8Bit(Color.kWhite))),
                moduleMechanisms[3]
                        .getRoot("RootDirection", 0.5, 0.5)
                        .append(
                                new MechanismLigament2d(
                                        "Direction", 0.1, 0, 0, new Color8Bit(Color.kWhite))),
            };

    /* Accept the swerve drive state and telemeterize it to smartdashboard */
    public void telemeterize(Pose2d pose, double odometryPeriod, SwerveModuleState[] moduleStates) {
        if (pose == null || moduleStates == null || moduleStates.length < 4) {
            return;
        }
        /* Telemeterize the pose */
        Logger.recordOutput("Drive/Viz/Pose", pose);
        Logger.recordOutput(
                "Drive/Viz/Pose3d",
                new Pose3d(
                        pose.getX(),
                        pose.getY(),
                        0.0,
                        new Rotation3d(0.0, 0.0, pose.getRotation().getRadians())));

        // Always update field pose for Elastic dashboard
        field.setRobotPose(pose);

        /* Telemeterize the robot's general speeds */
        double currentTime = Logger.getTimestamp();
        double diffTime = currentTime - lastTime;
        lastTime = currentTime;
        Translation2d distanceDiff = pose.minus(lastPose).getTranslation();
        lastPose = pose;

        if (diffTime > 1e-9) {
            Translation2d velocities = distanceDiff.div(diffTime);
            Logger.recordOutput("Drive/Viz/Speed", velocities.getNorm());
            Logger.recordOutput("Drive/Viz/VelocityX", velocities.getX());
            Logger.recordOutput("Drive/Viz/VelocityY", velocities.getY());
        }
        Logger.recordOutput("Drive/Viz/OdomPeriod", odometryPeriod);
        Logger.recordOutput("Drive/Viz/ModuleStatesCurrent", moduleStates);

        /* Telemeterize the module's states */
        for (int i = 0; i < 4; ++i) {
            moduleSpeeds[i].setAngle(moduleStates[i].angle);
            moduleDirections[i].setAngle(moduleStates[i].angle);
            moduleSpeeds[i].setLength(moduleStates[i].speedMetersPerSecond / (2 * MaxSpeed));
        }
    }
}
