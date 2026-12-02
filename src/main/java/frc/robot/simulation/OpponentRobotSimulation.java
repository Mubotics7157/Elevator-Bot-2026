package frc.robot.simulation;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.lib.util.FieldConstants;
import frc.robot.util.LoggedTunableNumber;
import java.util.Random;
import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.drivesims.COTS;
import org.ironmaple.simulation.drivesims.SelfControlledSwerveDriveSimulation;
import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;
import org.ironmaple.simulation.drivesims.configs.DriveTrainSimulationConfig;
import org.littletonrobotics.junction.Logger;

/**
 * Simulates 3 opponent robots on the field for driver practice. Each opponent's behavior is
 * selectable from the dashboard. Registered drivetrains automatically collide with the player robot
 * and each other via maple-sim physics.
 */
public class OpponentRobotSimulation {

    private static final int NUM_OPPONENTS = 3;

    // Tunable parameters
    private static final LoggedTunableNumber maxSpeed =
            new LoggedTunableNumber("Simulation/Opponents/MaxSpeed", 5.5);
    private static final LoggedTunableNumber maxAngularSpeed =
            new LoggedTunableNumber("Simulation/Opponents/MaxAngularSpeed", 10.0);
    private static final LoggedTunableNumber wanderSpeed =
            new LoggedTunableNumber("Simulation/Opponents/WanderSpeed", 4.5);
    private static final LoggedTunableNumber cycleSpeed =
            new LoggedTunableNumber("Simulation/Opponents/CycleSpeed", 5.0);
    private static final LoggedTunableNumber chaseSpeed =
            new LoggedTunableNumber("Simulation/Opponents/ChaseSpeed", 5.0);
    private static final LoggedTunableNumber chaseOffsetMeters =
            new LoggedTunableNumber("Simulation/Opponents/ChaseOffsetMeters", 0.5);

    // Behavior options
    private static final String DISABLED = "Disabled";
    private static final String RANDOM_WANDER = "Random Wander";
    private static final String CYCLE = "Cycle";
    private static final String DEFENSIVE_CHASE = "Defensive Chase";
    private static final String JOYSTICK = "Joystick";

    private final SwerveDriveSimulation playerDriveSim;
    private final SelfControlledSwerveDriveSimulation[] opponents;
    private final SendableChooser<String>[] behaviorChoosers;

    // Wander state per opponent
    private final Translation2d[] wanderTargets;
    private final Random random = new Random();

    // Cycle state per opponent
    private final boolean[] cycleAtWaypointA; // true = heading to A, false = heading to B
    private final double[] cyclePauseStartTime; // Timer for pause at waypoints
    private final boolean[] cyclePausing;

    // Track previous behavior to detect transitions
    private final String[] previousBehavior;

    // Joystick controllers for manual control (ports 3, 4, 5)
    private final XboxController[] joysticks;

    @SuppressWarnings("unchecked")
    public OpponentRobotSimulation(SwerveDriveSimulation playerDriveSim) {
        this.playerDriveSim = playerDriveSim;
        this.opponents = new SelfControlledSwerveDriveSimulation[NUM_OPPONENTS];
        this.behaviorChoosers = new SendableChooser[NUM_OPPONENTS];
        this.wanderTargets = new Translation2d[NUM_OPPONENTS];
        this.cycleAtWaypointA = new boolean[NUM_OPPONENTS];
        this.cyclePauseStartTime = new double[NUM_OPPONENTS];
        this.cyclePausing = new boolean[NUM_OPPONENTS];
        this.previousBehavior = new String[NUM_OPPONENTS];
        this.joysticks = new XboxController[NUM_OPPONENTS];

        for (int i = 0; i < NUM_OPPONENTS; i++) {
            // Build drivetrain config: 55kg, 0.8m x 0.8m, MK4i L2 with KrakenX60, Pigeon2
            DriveTrainSimulationConfig config =
                    DriveTrainSimulationConfig.Default()
                            .withRobotMass(Kilograms.of(55))
                            .withBumperSize(Meters.of(0.8), Meters.of(0.8))
                            .withGyro(COTS.ofPigeon2())
                            .withSwerveModule(
                                    COTS.ofMark4i(
                                            DCMotor.getKrakenX60(1),
                                            DCMotor.getKrakenX60(1),
                                            1.0,
                                            2));

            // Create SwerveDriveSimulation at queening pose off-field
            Pose2d startPose = getQueeningPose(i);
            SwerveDriveSimulation swerveSim = new SwerveDriveSimulation(config, startPose);

            // Register with arena for collision physics
            SimulatedArena.getInstance().addDriveTrainSimulation(swerveSim);

            // Wrap for easy velocity control
            opponents[i] = new SelfControlledSwerveDriveSimulation(swerveSim);

            // Create behavior chooser — all opponents chase by default
            behaviorChoosers[i] = new SendableChooser<>();
            behaviorChoosers[i].addOption(DISABLED, DISABLED);
            behaviorChoosers[i].addOption(RANDOM_WANDER, RANDOM_WANDER);
            behaviorChoosers[i].addOption(CYCLE, CYCLE);
            behaviorChoosers[i].setDefaultOption(DEFENSIVE_CHASE, DEFENSIVE_CHASE);
            behaviorChoosers[i].addOption(JOYSTICK, JOYSTICK);
            SmartDashboard.putData("Simulation/Opponent" + i + "/Behavior", behaviorChoosers[i]);

            // Initialize wander targets
            wanderTargets[i] = randomFieldPoint();

            // Initialize cycle state
            cycleAtWaypointA[i] = true;
            cyclePauseStartTime[i] = 0.0;
            cyclePausing[i] = false;

            // Joystick on ports 3, 4, 5
            joysticks[i] = new XboxController(3 + i);

            // Track initial behavior for transition detection
            previousBehavior[i] = DISABLED;
        }
    }

    /** Called at 20ms from Robot.robotPeriodic(). */
    public void update() {
        Pose2d[] allPoses = new Pose2d[NUM_OPPONENTS];

        for (int i = 0; i < NUM_OPPONENTS; i++) {
            String behavior = behaviorChoosers[i].getSelected();
            if (behavior == null) {
                behavior = DISABLED;
            }

            // Teleport onto field when transitioning from disabled/off-field to active
            if (!behavior.equals(DISABLED) && isOffField(opponents[i])) {
                opponents[i].setSimulationWorldPose(
                        new Pose2d(randomFieldPoint(), new Rotation2d()));
            }
            previousBehavior[i] = behavior;

            switch (behavior) {
                case RANDOM_WANDER:
                    updateRandomWander(i);
                    break;
                case CYCLE:
                    updateCycle(i);
                    break;
                case DEFENSIVE_CHASE:
                    updateDefensiveChase(i);
                    break;
                case JOYSTICK:
                    updateJoystick(i);
                    break;
                case DISABLED:
                default:
                    updateDisabled(i);
                    break;
            }

            try {
                opponents[i].periodic();
            } catch (ArrayIndexOutOfBoundsException e) {
                // First tick: arena sim thread hasn't cached module positions yet
            }

            Pose2d pose = opponents[i].getActualPoseInSimulationWorld();
            allPoses[i] = pose;

            Logger.recordOutput("Simulation/Opponent" + i + "/Pose", pose);
            Logger.recordOutput("Simulation/Opponent" + i + "/Behavior", behavior);
        }

        Logger.recordOutput("Simulation/Opponents/AllPoses", allPoses);
    }

    private void updateDisabled(int i) {
        opponents[i].setSimulationWorldPose(getQueeningPose(i));
        opponents[i].runChassisSpeeds(new ChassisSpeeds(), new Translation2d(), false, false);
    }

    private void updateRandomWander(int i) {
        Pose2d currentPose = opponents[i].getActualPoseInSimulationWorld();
        Translation2d error = wanderTargets[i].minus(currentPose.getTranslation());
        double distance = error.getNorm();

        // Pick new target on arrival
        if (distance < 0.3) {
            wanderTargets[i] = randomFieldPoint();
            error = wanderTargets[i].minus(currentPose.getTranslation());
            distance = error.getNorm();
        }

        ChassisSpeeds speeds =
                driveToPoint(
                        currentPose, wanderTargets[i], wanderSpeed.get(), maxAngularSpeed.get());
        opponents[i].runChassisSpeeds(speeds, new Translation2d(), true, true);
    }

    private void updateCycle(int i) {
        Pose2d currentPose = opponents[i].getActualPoseInSimulationWorld();

        // Cycle waypoints
        Translation2d waypointA =
                new Translation2d(
                        FieldConstants.Depot.depotCenter.getX(),
                        FieldConstants.Depot.depotCenter.getY());
        Translation2d waypointB =
                new Translation2d(
                        FieldConstants.Hub.topCenterPoint.getX() + 2.0,
                        FieldConstants.fieldWidth / 2.0);

        Translation2d target = cycleAtWaypointA[i] ? waypointA : waypointB;

        double distance = target.getDistance(currentPose.getTranslation());

        // Handle pause at waypoints
        if (cyclePausing[i]) {
            opponents[i].runChassisSpeeds(new ChassisSpeeds(), new Translation2d(), false, false);
            if (Timer.getFPGATimestamp() - cyclePauseStartTime[i] >= 0.5) {
                cyclePausing[i] = false;
                cycleAtWaypointA[i] = !cycleAtWaypointA[i];
            }
            return;
        }

        // Arrived at waypoint
        if (distance < 0.3) {
            cyclePausing[i] = true;
            cyclePauseStartTime[i] = Timer.getFPGATimestamp();
            opponents[i].runChassisSpeeds(new ChassisSpeeds(), new Translation2d(), false, false);
            return;
        }

        ChassisSpeeds speeds =
                driveToPoint(currentPose, target, cycleSpeed.get(), maxAngularSpeed.get());
        opponents[i].runChassisSpeeds(speeds, new Translation2d(), true, true);
    }

    private void updateDefensiveChase(int i) {
        Pose2d currentPose = opponents[i].getActualPoseInSimulationWorld();
        Pose2d playerPose = playerDriveSim.getSimulatedDriveTrainPose();

        // Target is offset distance from player
        Translation2d toPlayer = playerPose.getTranslation().minus(currentPose.getTranslation());
        double distToPlayer = toPlayer.getNorm();
        double offset = chaseOffsetMeters.get();

        Translation2d target;
        if (distToPlayer > offset) {
            // Drive toward player, stopping at offset distance
            target = playerPose.getTranslation().minus(toPlayer.div(distToPlayer).times(offset));
        } else {
            // Already close enough, stay in place
            opponents[i].runChassisSpeeds(new ChassisSpeeds(), new Translation2d(), false, false);
            return;
        }

        ChassisSpeeds speeds =
                driveToPoint(currentPose, target, chaseSpeed.get(), maxAngularSpeed.get());
        opponents[i].runChassisSpeeds(speeds, new Translation2d(), true, true);
    }

    private void updateJoystick(int i) {
        XboxController controller = joysticks[i];
        double vx = -controller.getLeftY() * maxSpeed.get();
        double vy = -controller.getLeftX() * maxSpeed.get();
        double omega = -controller.getRightX() * maxAngularSpeed.get();

        // Apply deadband
        if (Math.abs(vx) < 0.1) vx = 0;
        if (Math.abs(vy) < 0.1) vy = 0;
        if (Math.abs(omega) < 0.3) omega = 0;

        ChassisSpeeds speeds = new ChassisSpeeds(vx, vy, omega);
        opponents[i].runChassisSpeeds(speeds, new Translation2d(), true, true);
    }

    /**
     * P-controller to drive to a target point. Returns field-relative ChassisSpeeds.
     *
     * @param currentPose current robot pose
     * @param targetPoint target translation on the field
     * @param maxSpeedMps maximum linear speed
     * @param maxOmega maximum angular speed
     * @return field-relative ChassisSpeeds
     */
    private static ChassisSpeeds driveToPoint(
            Pose2d currentPose, Translation2d targetPoint, double maxSpeedMps, double maxOmega) {
        Translation2d error = targetPoint.minus(currentPose.getTranslation());
        double distance = error.getNorm();

        if (distance < 0.1) {
            return new ChassisSpeeds();
        }

        // P-gain of 2.0 on distance
        double speed = Math.min(distance * 2.0, maxSpeedMps);
        Translation2d direction = error.div(distance);
        double vx = direction.getX() * speed;
        double vy = direction.getY() * speed;

        // Face toward target
        Rotation2d targetHeading = error.getAngle();
        double headingError = targetHeading.minus(currentPose.getRotation()).getRadians();
        double omega = MathUtil.clamp(headingError * 4.0, -maxOmega, maxOmega);

        return new ChassisSpeeds(vx, vy, omega);
    }

    /** Returns true if the robot is outside the field boundaries. */
    private static boolean isOffField(SelfControlledSwerveDriveSimulation sim) {
        Translation2d pos = sim.getActualPoseInSimulationWorld().getTranslation();
        return pos.getX() < 0
                || pos.getX() > FieldConstants.fieldLength
                || pos.getY() < 0
                || pos.getY() > FieldConstants.fieldWidth;
    }

    /** Returns a queening pose off-field for the given opponent index. */
    private static Pose2d getQueeningPose(int index) {
        return new Pose2d(-2 - index * 2, 0, new Rotation2d());
    }

    /** Returns a random point within the field boundaries. */
    private Translation2d randomFieldPoint() {
        double margin = 1.0; // stay 1m from walls
        double x = margin + random.nextDouble() * (FieldConstants.fieldLength - 2 * margin);
        double y = margin + random.nextDouble() * (FieldConstants.fieldWidth - 2 * margin);
        return new Translation2d(x, y);
    }
}
