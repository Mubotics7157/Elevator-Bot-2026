package frc.robot.auto;

import com.team254.lib.pathplanner.auto.AutoBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.ParallelDeadlineGroup;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.RobotState;
import frc.robot.auto.AutoUtil.AutoShootPosition;
import frc.robot.auto.AutoUtil.IntakeLocation;
import frc.robot.auto.AutoUtil.StartSide;
import frc.robot.commands.PathfindingAutoAlignCommand;
import frc.robot.lib.rebuilt.FieldLocation;
import frc.robot.subsystems.drive.DriveSubsystem;
import frc.robot.subsystems.shooter.TurretManager;
import frc.robot.subsystems.superstructure.Superstructure;
import frc.robot.subsystems.superstructure.Superstructure.Goal;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.Logger;

/**
 * Builder for creating modular autonomous routines with 2 customizable cycles.
 *
 * <p>Each cycle consists of:
 *
 * <ol>
 *   <li>Drive to intake location while intaking
 *   <li>Return to shooting position (or stay in place)
 *   <li>Shoot
 * </ol>
 *
 * <p>For CENTER intake, uses pre-computed Choreo paths (rush + return). For DEPOT/OUTPOST, uses
 * PathPlanner pathfinding.
 */
public class ModularAutoBuilder {

    private static final double SHOOT_TIMEOUT_SECONDS = 3.0;
    private static final double AIM_TIMEOUT_SECONDS = 0.5;

    private final DriveSubsystem drive;
    private final RobotState robotState;
    private final Superstructure superstructure;
    private final TurretManager turretManager;
    private final BooleanSupplier isRedAlliance;

    // Configuration
    private StartSide startSide = StartSide.LEFT_TRENCH;
    private IntakeLocation firstIntake = IntakeLocation.CENTER;
    private AutoShootPosition firstShootPos = AutoShootPosition.SHOOT_IN_PLACE;
    private IntakeLocation secondIntake = IntakeLocation.CENTER;
    private AutoShootPosition secondShootPos = AutoShootPosition.SHOOT_IN_PLACE;

    public ModularAutoBuilder(
            DriveSubsystem drive,
            RobotState robotState,
            Superstructure superstructure,
            TurretManager turretManager,
            BooleanSupplier isRedAlliance) {
        this.drive = drive;
        this.robotState = robotState;
        this.superstructure = superstructure;
        this.turretManager = turretManager;
        this.isRedAlliance = isRedAlliance;
    }

    public ModularAutoBuilder startSide(StartSide side) {
        this.startSide = side;
        return this;
    }

    public ModularAutoBuilder firstIntake(IntakeLocation location) {
        this.firstIntake = location;
        return this;
    }

    public ModularAutoBuilder firstShootPos(AutoShootPosition position) {
        this.firstShootPos = position;
        return this;
    }

    public ModularAutoBuilder secondIntake(IntakeLocation location) {
        this.secondIntake = location;
        return this;
    }

    public ModularAutoBuilder secondShootPos(AutoShootPosition position) {
        this.secondShootPos = position;
        return this;
    }

    /** Build the complete 2-cycle autonomous command. */
    public Command build() {
        SequentialCommandGroup sequence = new SequentialCommandGroup();

        // Initialize
        sequence.addCommands(
                logState("STARTING"),
                Commands.runOnce(
                        () -> {
                            Pose2d startPose = startSide.getPose(isRedAlliance.getAsBoolean());
                            drive.resetOdometry(startPose);
                            turretManager.trackHub();
                            Logger.recordOutput("ModularAuto/StartPose", startPose);
                        }));

        // Special case: MIDDLE start + DEPOT intake — after the depot cycle, just keep
        // shooting in place for the remainder of the auto period instead of stopping.
        boolean middleDepotAuto =
                startSide == StartSide.MIDDLE && firstIntake == IntakeLocation.DEPOT;

        // Cycle 1 (skip entirely if DO_NOTHING)
        if (firstIntake != IntakeLocation.DO_NOTHING) {
            sequence.addCommands(
                    logState("CYCLE1_INTAKE"),
                    buildIntakeCommand(firstIntake, false),
                    logState("CYCLE1_SHOOT"),
                    middleDepotAuto
                            ? buildShootForeverCommand()
                            : buildShootCommand(firstShootPos));
        }

        // Cycle 2 (skip entirely if DO_NOTHING, or when shooting forever in middle depot auto)
        if (!middleDepotAuto && secondIntake != IntakeLocation.DO_NOTHING) {
            sequence.addCommands(
                    logState("CYCLE1_RESET"),
                    buildResetCommand(),
                    logState("CYCLE2_INTAKE"),
                    buildIntakeCommand(secondIntake, true),
                    logState("CYCLE2_SHOOT"),
                    buildShootCommand(secondShootPos));
        }

        // Cleanup (skipped for middle depot auto so the shoot-forever command keeps running)
        if (!middleDepotAuto) {
            sequence.addCommands(
                    logState("COMPLETED"),
                    Commands.runOnce(() -> superstructure.setGoal(Goal.IDLE)));
        }

        return sequence.withName("ModularAuto");
    }

    /**
     * Build the intake portion of a cycle. CENTER: Rush to center (Choreo) while intaking, then
     * return (Choreo). Uses alternate "2" paths for the second cycle. DEPOT: Follow depot Choreo
     * path while intaking. OUTPOST: Pathfind while intaking.
     *
     * @param location the intake location
     * @param isSecondCycle true if this is the second cycle (uses "2" center paths)
     */
    private Command buildIntakeCommand(IntakeLocation location, boolean isSecondCycle) {
        return switch (location) {
            case CENTER -> buildCenterIntakeCycle(isSecondCycle);
            case DEPOT -> buildDepotIntakeCycle();
            case OUTPOST -> buildPathfindIntake(location);
            case PRELOAD -> buildPreloadRushCycle();
            case DO_NOTHING -> Commands.none();
        };
    }

    /**
     * Center intake cycle: Start deploying intake and rush to center immediately, then return to
     * trench. Uses alternate "2" paths for the second cycle.
     *
     * @param isSecondCycle true to use the offset "2" paths for the second center cycle
     */
    private Command buildCenterIntakeCycle(boolean isSecondCycle) {
        String rushPath =
                isSecondCycle
                        ? startSide.getCenterRush2PathName()
                        : startSide.getCenterRushPathName();
        String returnPath =
                isSecondCycle
                        ? startSide.getCenterReturn2PathName()
                        : startSide.getCenterReturnPathName();

        // Load paths now (at build time) so we can check if they exist
        boolean rushExists = AutoUtil.trajectoryExists(rushPath);
        boolean returnExists = AutoUtil.trajectoryExists(returnPath);

        // Build rush command - start intake and driving together
        Command rushCommand;
        if (rushExists) {
            Command choreoCommand =
                    AutoUtil.followChoreoPath(drive, robotState, rushPath, isRedAlliance);

            rushCommand =
                    Commands.sequence(
                            Commands.runOnce(
                                    () ->
                                            Logger.recordOutput(
                                                    "ModularAuto/Action",
                                                    "STARTING_RUSH_WITH_INTAKE_" + rushPath)),
                            Commands.deadline(
                                    choreoCommand,
                                    superstructure.run(
                                            () -> superstructure.setGoal(Goal.INTAKING))),
                            Commands.runOnce(
                                    () ->
                                            Logger.recordOutput(
                                                    "ModularAuto/Action",
                                                    "FINISHED_RUSH_" + rushPath)));
        } else {
            rushCommand =
                    Commands.runOnce(
                            () ->
                                    Logger.recordOutput(
                                            "ModularAuto/Warning",
                                            "MISSING_RUSH_PATH: " + rushPath));
        }

        // Build return command
        Command returnCommand;
        if (returnExists) {
            Command choreoCommand =
                    AutoUtil.followChoreoPath(drive, robotState, returnPath, isRedAlliance);
            returnCommand =
                    Commands.sequence(
                            Commands.runOnce(
                                    () ->
                                            Logger.recordOutput(
                                                    "ModularAuto/Action",
                                                    "STARTING_RETURN_" + returnPath)),
                            choreoCommand,
                            Commands.runOnce(
                                    () ->
                                            Logger.recordOutput(
                                                    "ModularAuto/Action",
                                                    "FINISHED_RETURN_" + returnPath)));
        } else {
            returnCommand =
                    Commands.runOnce(
                            () ->
                                    Logger.recordOutput(
                                            "ModularAuto/Warning",
                                            "MISSING_RETURN_PATH: " + returnPath));
        }

        // Intentionally do not stow the intake after the return path — the following
        // shoot command keeps the intake deployed anyway and stowing just wastes motion.
        return Commands.sequence(
                        Commands.runOnce(
                                () -> {
                                    Logger.recordOutput("ModularAuto/RushPathName", rushPath);
                                    Logger.recordOutput("ModularAuto/ReturnPathName", returnPath);
                                    Logger.recordOutput("ModularAuto/RushPathExists", rushExists);
                                    Logger.recordOutput(
                                            "ModularAuto/ReturnPathExists", returnExists);
                                }),
                        rushCommand,
                        returnCommand)
                .withName("CenterIntakeCycle");
    }

    /**
     * Depot intake cycle: Start deploying intake and the depot Choreo path immediately. If a depot
     * return path exists for this start side, follow it after the rush; otherwise the shoot command
     * that follows will pathfind to the chosen shooting position.
     */
    private Command buildDepotIntakeCycle() {
        String depotPath = startSide.getDepotRushPathName();
        String depotReturnPath = startSide.getDepotReturnPathName();
        boolean depotExists = AutoUtil.trajectoryExists(depotPath);
        boolean depotReturnExists = AutoUtil.trajectoryExists(depotReturnPath);

        if (!depotExists) {
            return Commands.runOnce(
                            () ->
                                    Logger.recordOutput(
                                            "ModularAuto/Warning",
                                            "MISSING_DEPOT_PATH: " + depotPath))
                    .withName("DepotIntakeCycle_Missing");
        }

        Command rushCommand =
                AutoUtil.followChoreoPath(drive, robotState, depotPath, isRedAlliance);

        SequentialCommandGroup sequence = new SequentialCommandGroup();
        sequence.addCommands(
                Commands.runOnce(
                        () -> {
                            Logger.recordOutput("ModularAuto/DepotPathName", depotPath);
                            Logger.recordOutput("ModularAuto/DepotReturnPathName", depotReturnPath);
                            Logger.recordOutput(
                                    "ModularAuto/DepotReturnPathExists", depotReturnExists);
                            Logger.recordOutput(
                                    "ModularAuto/Action", "STARTING_DEPOT_" + depotPath);
                        }),
                Commands.deadline(
                        rushCommand,
                        superstructure.run(() -> superstructure.setGoal(Goal.INTAKING))),
                Commands.runOnce(
                        () ->
                                Logger.recordOutput(
                                        "ModularAuto/Action", "FINISHED_DEPOT_" + depotPath)));

        if (depotReturnExists) {
            Command returnCommand =
                    AutoUtil.followChoreoPath(drive, robotState, depotReturnPath, isRedAlliance);
            sequence.addCommands(
                    Commands.runOnce(
                            () ->
                                    Logger.recordOutput(
                                            "ModularAuto/Action",
                                            "STARTING_DEPOT_RETURN_" + depotReturnPath)),
                    returnCommand,
                    Commands.runOnce(
                            () ->
                                    Logger.recordOutput(
                                            "ModularAuto/Action",
                                            "FINISHED_DEPOT_RETURN_" + depotReturnPath)));
        }

        // Intentionally do not stow the intake after the depot paths — the following
        // shoot command keeps the intake deployed anyway and stowing just wastes motion.
        return sequence.withName("DepotIntakeCycle");
    }

    /**
     * Preload rush cycle: Follow the PreloadRush path without deploying intake (game piece is
     * already preloaded). The shoot command that follows will handle shooting.
     */
    private Command buildPreloadRushCycle() {
        String preloadPath = startSide.getPreloadRushPathName();
        boolean preloadExists = AutoUtil.trajectoryExists(preloadPath);

        if (preloadExists) {
            Command choreoCommand =
                    AutoUtil.followChoreoPath(drive, robotState, preloadPath, isRedAlliance);

            return Commands.sequence(
                            Commands.runOnce(
                                    () -> {
                                        Logger.recordOutput(
                                                "ModularAuto/PreloadPathName", preloadPath);
                                        Logger.recordOutput(
                                                "ModularAuto/Action",
                                                "STARTING_PRELOAD_RUSH_" + preloadPath);
                                    }),
                            choreoCommand,
                            Commands.runOnce(
                                    () ->
                                            Logger.recordOutput(
                                                    "ModularAuto/Action",
                                                    "FINISHED_PRELOAD_RUSH_" + preloadPath)))
                    .withName("PreloadRushCycle");
        } else {
            return Commands.runOnce(
                            () ->
                                    Logger.recordOutput(
                                            "ModularAuto/Warning",
                                            "MISSING_PRELOAD_PATH: " + preloadPath))
                    .withName("PreloadRushCycle_Missing");
        }
    }

    /** Pathfind back to the starting pose to reset position for branching into the next cycle. */
    private Command buildResetCommand() {
        return Commands.sequence(
                        Commands.runOnce(
                                () ->
                                        Logger.recordOutput(
                                                "ModularAuto/Action", "STARTING_RESET_PATHFIND")),
                        Commands.defer(
                                () -> {
                                    Pose2d targetPose =
                                            startSide.getPose(isRedAlliance.getAsBoolean());
                                    Logger.recordOutput("ModularAuto/ResetTargetPose", targetPose);
                                    return AutoBuilder.pathfindToPose(
                                            targetPose,
                                            PathfindingAutoAlignCommand.pathfindConstraints);
                                },
                                java.util.Set.of(drive)),
                        Commands.runOnce(
                                () ->
                                        Logger.recordOutput(
                                                "ModularAuto/Action", "FINISHED_RESET_PATHFIND")))
                .withName("ResetPathfind");
    }

    /** Start deploying intake and pathfind to depot/outpost immediately. */
    private Command buildPathfindIntake(IntakeLocation location) {
        FieldLocation fieldLoc = location.getFieldLocation();
        if (fieldLoc == null) {
            return Commands.none();
        }

        Command driveCommand =
                new PathfindingAutoAlignCommand(drive, robotState, () -> fieldLoc, isRedAlliance);

        return Commands.deadline(
                        driveCommand,
                        superstructure.run(() -> superstructure.setGoal(Goal.INTAKING)))
                .withName("PathfindIntake_" + location.name());
    }

    /**
     * Build the shoot portion of a cycle. SHOOT_IN_PLACE: Just shoot where we are Other positions:
     * Drive to position with flywheel prespin, then shoot
     */
    private Command buildShootCommand(AutoShootPosition shootPos) {
        if (!shootPos.requiresDriving()) {
            // Shoot in place
            return Commands.sequence(
                            Commands.runOnce(
                                    () ->
                                            Logger.recordOutput(
                                                    "ModularAuto/Action", "ShootInPlace")),
                            Commands.runOnce(() -> superstructure.setGoal(Goal.SHOOTING)),
                            Commands.waitUntil(turretManager::areBothAtTarget)
                                    .withTimeout(AIM_TIMEOUT_SECONDS),
                            superstructure
                                    .run(() -> superstructure.setGoal(Goal.SHOOTING))
                                    .withTimeout(SHOOT_TIMEOUT_SECONDS),
                            Commands.runOnce(() -> superstructure.setGoal(Goal.IDLE)))
                    .withName("ShootInPlace");
        }

        // Drive to shooting position with prespin, then shoot
        FieldLocation fieldLoc = shootPos.getFieldLocation();
        Command driveCommand =
                new PathfindingAutoAlignCommand(drive, robotState, () -> fieldLoc, isRedAlliance);

        return Commands.sequence(
                        Commands.runOnce(
                                () ->
                                        Logger.recordOutput(
                                                "ModularAuto/Action",
                                                "DriveToShoot_" + shootPos.name())),
                        // Drive while prespinning
                        new ParallelDeadlineGroup(
                                driveCommand,
                                superstructure.run(() -> superstructure.setGoal(Goal.SHOOTING))),
                        // Shoot on arrival
                        Commands.waitUntil(turretManager::areBothAtTarget)
                                .withTimeout(AIM_TIMEOUT_SECONDS),
                        superstructure
                                .run(() -> superstructure.setGoal(Goal.SHOOTING))
                                .withTimeout(SHOOT_TIMEOUT_SECONDS),
                        Commands.runOnce(() -> superstructure.setGoal(Goal.IDLE)))
                .withName("DriveAndShoot_" + shootPos.name());
    }

    /**
     * Build a shoot-in-place command that runs indefinitely, used for the middle depot auto where
     * the robot should stay in place shooting for the remainder of the auto period.
     */
    private Command buildShootForeverCommand() {
        return Commands.sequence(
                        Commands.runOnce(
                                () -> Logger.recordOutput("ModularAuto/Action", "ShootForever")),
                        Commands.runOnce(() -> superstructure.setGoal(Goal.SHOOTING)),
                        superstructure.run(() -> superstructure.setGoal(Goal.SHOOTING)))
                .withName("ShootForever");
    }

    private Command logState(String state) {
        return Commands.runOnce(
                () -> {
                    Logger.recordOutput("ModularAuto/State", state);
                    Logger.recordOutput("ModularAuto/Time", Timer.getFPGATimestamp());
                });
    }

    /** Get starting pose for this configuration. */
    public Pose2d getStartingPose() {
        return startSide.getPose(isRedAlliance.getAsBoolean());
    }
}
