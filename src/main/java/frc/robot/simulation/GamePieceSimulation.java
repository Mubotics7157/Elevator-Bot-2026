package frc.robot.simulation;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.lib.util.FieldConstants;
import frc.robot.subsystems.shooter.turret.TurretConstants;
import frc.robot.subsystems.shooter.turret.TurretConstants.TurretSide;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.ironmaple.simulation.IntakeSimulation;
import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;
import org.ironmaple.simulation.gamepieces.GamePieceProjectile;
import org.ironmaple.simulation.seasonspecific.rebuilt2026.RebuiltFuelOnField;
import org.littletonrobotics.junction.Logger;

/**
 * Central coordinator for game piece simulation in the 2026 REBUILT game. Manages intake
 * simulation, dual-shooter ball spawning, trajectory visualization, and hub scoring.
 */
public class GamePieceSimulation {

    // Flywheel effective radius for RPM -> m/s conversion (tunable)
    private static final double FLYWHEEL_EFFECTIVE_RADIUS_M = 0.0508; // 2 inches

    // Intake dimensions
    private static final double INTAKE_WIDTH_M = 0.6; // ~24" intake width
    private static final double INTAKE_EXTENDED_LENGTH_M = 0.3; // over-the-bumper reach

    // Shooting rate: both shooters fire simultaneously every 0.25s
    private static final double SHOT_INTERVAL_SEC = 0.25;

    private final SwerveDriveSimulation driveSim;
    private final IntakeSimulation intakeSimulation;

    // Thread-safe trajectory buffer (callbacks fire on 5ms sim thread)
    private final List<List<Pose3d>> trajectoryBuffer =
            Collections.synchronizedList(new ArrayList<>());

    // Shot timing
    private double lastShotTimeSec = 0.0;

    // Scoring
    private int scoredCount = 0;

    // State suppliers (wired from RobotContainer)
    private BooleanSupplier intakingSupplier = () -> false;
    private BooleanSupplier shootingActiveSupplier = () -> false;
    private DoubleSupplier leftTurretAngleRad = () -> Math.PI;
    private DoubleSupplier leftHoodAngleRad = () -> 0.0;
    private DoubleSupplier leftFlywheelRPM = () -> 0.0;
    private DoubleSupplier rightTurretAngleRad = () -> Math.PI;
    private DoubleSupplier rightHoodAngleRad = () -> 0.0;
    private DoubleSupplier rightFlywheelRPM = () -> 0.0;
    private BooleanSupplier isRedAllianceSupplier = () -> false;

    public GamePieceSimulation(SwerveDriveSimulation driveSim) {
        this.driveSim = driveSim;

        // Create over-the-bumper intake on the BACK of the robot
        intakeSimulation =
                IntakeSimulation.OverTheBumperIntake(
                        "Fuel",
                        driveSim,
                        Meters.of(INTAKE_WIDTH_M),
                        Meters.of(INTAKE_EXTENDED_LENGTH_M),
                        IntakeSimulation.IntakeSide.FRONT,
                        100);

        intakeSimulation.register();
    }

    /** Called from robotPeriodic() at 20ms. */
    public void update() {
        // Control intake start/stop based on superstructure state
        if (intakingSupplier.getAsBoolean()) {
            if (!intakeSimulation.isRunning()) {
                intakeSimulation.startIntake();
            }
        } else {
            if (intakeSimulation.isRunning()) {
                intakeSimulation.stopIntake();
            }
        }

        // Handle shooting: both shooters fire simultaneously.
        if (shootingActiveSupplier.getAsBoolean()) {
            double now = Timer.getFPGATimestamp();
            if (now - lastShotTimeSec >= SHOT_INTERVAL_SEC) {
                lastShotTimeSec = now;
                // Fire both shooters simultaneously
                spawnProjectile(TurretSide.LEFT);
                spawnProjectile(TurretSide.RIGHT);
            }
        } else {
            // Reset shot timer so first shot fires immediately when shooting starts
            lastShotTimeSec = Timer.getFPGATimestamp() - SHOT_INTERVAL_SEC;
        }

        // Log state
        Logger.recordOutput("Simulation/BallsInRobot", intakeSimulation.getGamePiecesAmount());
        Logger.recordOutput("Simulation/ScoredCount", scoredCount);

        // Log fuel positions on field
        Pose3d[] fuelOnField = SimulatedArena.getInstance().getGamePiecesArrayByType("Fuel");
        Logger.recordOutput("Simulation/FuelOnField", fuelOnField);

        // Collect and log trajectories (thread-safe read+clear)
        List<Pose3d[]> trajectoriesToLog = new ArrayList<>();
        synchronized (trajectoryBuffer) {
            for (List<Pose3d> traj : trajectoryBuffer) {
                trajectoriesToLog.add(traj.toArray(new Pose3d[0]));
            }
            trajectoryBuffer.clear();
        }
        Logger.recordOutput(
                "Simulation/BallTrajectories", trajectoriesToLog.toArray(new Pose3d[0][]));
    }

    private void spawnProjectile(TurretSide side) {
        // Consume a ball from the intake
        if (!intakeSimulation.obtainGamePieceFromIntake()) {
            return; // No balls available
        }

        // Get current robot state
        Translation2d robotPosition = driveSim.getSimulatedDriveTrainPose().getTranslation();
        Rotation2d robotHeading = driveSim.getSimulatedDriveTrainPose().getRotation();
        ChassisSpeeds chassisSpeeds = driveSim.getDriveTrainSimulatedChassisSpeedsFieldRelative();

        // Get shooter parameters for this side
        double turretAngle;
        double hoodAngle;
        double flywheelRpm;
        if (side == TurretSide.LEFT) {
            turretAngle = leftTurretAngleRad.getAsDouble();
            hoodAngle = leftHoodAngleRad.getAsDouble();
            flywheelRpm = leftFlywheelRPM.getAsDouble();
        } else {
            turretAngle = rightTurretAngleRad.getAsDouble();
            hoodAngle = rightHoodAngleRad.getAsDouble();
            flywheelRpm = rightFlywheelRPM.getAsDouble();
        }

        // Field-relative shooter facing = robot heading + turret angle
        Rotation2d shooterFacing = robotHeading.plus(new Rotation2d(turretAngle));

        // Launch speed from flywheel RPM
        double launchSpeedMps = (flywheelRpm * 2.0 * Math.PI / 60.0) * FLYWHEEL_EFFECTIVE_RADIUS_M;
        double groundSpeedMps = launchSpeedMps * Math.cos(hoodAngle);
        double verticalSpeedMps = launchSpeedMps * Math.sin(hoodAngle);

        // Compute field-relative initial position:
        // Rotate shooter mounting offset by ROBOT heading (not turret facing)
        Translation2d fieldRelativeOffset = side.mountingOffset.rotateBy(robotHeading);
        Translation2d initialPosition = robotPosition.plus(fieldRelativeOffset);

        // Compute field-relative initial velocity:
        // chassis translation + rotational contribution at shooter + launch velocity
        Translation2d chassisTranslation =
                new Translation2d(chassisSpeeds.vxMetersPerSecond, chassisSpeeds.vyMetersPerSecond);
        Translation2d rotationalContribution =
                fieldRelativeOffset
                        .rotateBy(Rotation2d.fromDegrees(90))
                        .times(chassisSpeeds.omegaRadiansPerSecond);
        Translation2d launchVelocity = new Translation2d(groundSpeedMps, shooterFacing);
        Translation2d initialVelocity =
                chassisTranslation.plus(rotationalContribution).plus(launchVelocity);

        // Hub target based on alliance
        Translation3d targetPosition =
                isRedAllianceSupplier.getAsBoolean()
                        ? FieldConstants.Hub.oppTopCenterPoint
                        : FieldConstants.Hub.topCenterPoint;

        // Create projectile using raw constructor (correct for turret-based shooters)
        GamePieceProjectile projectile =
                new GamePieceProjectile(
                        RebuiltFuelOnField.REBUILT_FUEL_INFO,
                        initialPosition,
                        initialVelocity,
                        TurretConstants.TURRET_HEIGHT_METERS,
                        verticalSpeedMps,
                        new Rotation3d(0, -hoodAngle, shooterFacing.getRadians()));

        // Configure target, scoring, trajectory, and ground behavior
        projectile
                .withTargetPosition(() -> targetPosition)
                .withHitTargetCallBack(() -> scoredCount++)
                .withProjectileTrajectoryDisplayCallBack(
                        trajectory -> trajectoryBuffer.add(new ArrayList<>(trajectory)))
                .enableBecomesGamePieceOnFieldAfterTouchGround();

        // Add to arena
        SimulatedArena.getInstance().addGamePieceProjectile(projectile);
    }

    // ==================== Supplier Setters ====================

    public void setIntakingSupplier(BooleanSupplier supplier) {
        this.intakingSupplier = supplier;
    }

    public void setShootingActiveSupplier(BooleanSupplier supplier) {
        this.shootingActiveSupplier = supplier;
    }

    public void setLeftTurretAngleRad(DoubleSupplier supplier) {
        this.leftTurretAngleRad = supplier;
    }

    public void setLeftHoodAngleRad(DoubleSupplier supplier) {
        this.leftHoodAngleRad = supplier;
    }

    public void setLeftFlywheelRPM(DoubleSupplier supplier) {
        this.leftFlywheelRPM = supplier;
    }

    public void setRightTurretAngleRad(DoubleSupplier supplier) {
        this.rightTurretAngleRad = supplier;
    }

    public void setRightHoodAngleRad(DoubleSupplier supplier) {
        this.rightHoodAngleRad = supplier;
    }

    public void setRightFlywheelRPM(DoubleSupplier supplier) {
        this.rightFlywheelRPM = supplier;
    }

    public void setIsRedAllianceSupplier(BooleanSupplier supplier) {
        this.isRedAllianceSupplier = supplier;
    }

    public IntakeSimulation getIntakeSimulation() {
        return intakeSimulation;
    }

    public int getScoredCount() {
        return scoredCount;
    }
}
