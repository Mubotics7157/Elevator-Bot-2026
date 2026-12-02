package frc.robot.auto;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.RobotContainer;
import frc.robot.auto.AutoUtil.AutoShootPosition;
import frc.robot.auto.AutoUtil.IntakeLocation;
import frc.robot.auto.AutoUtil.StartSide;
import frc.robot.commands.DriveCommands;
import frc.robot.commands.IntakeCommands;
import frc.robot.commands.LimelightCalibrationCommand;
import frc.robot.commands.ShooterCommands;
import frc.robot.commands.SpindexerCommands;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/**
 * Auto mode selector for modular autonomous routines with dashboard-selectable intake locations and
 * shooting positions.
 */
public class AutoModeSelector {

    public enum DesiredMode {
        DO_NOTHING,
        MODULAR_AUTO,
        // SysId characterization modes
        WHEEL_RADIUS_CHARACTERIZATION,
        SIMPLE_FF_CHARACTERIZATION,
        SYSID_QUASISTATIC_FORWARD,
        SYSID_QUASISTATIC_REVERSE,
        SYSID_DYNAMIC_FORWARD,
        SYSID_DYNAMIC_REVERSE,
        // Shooter characterization modes
        HOOD_FF_CHARACTERIZATION,
        FLYWHEEL_FF_CHARACTERIZATION,
        TURRET_FF_CHARACTERIZATION,
        // Gamepiece path characterization modes
        INTAKE_ROLLER_FF_CHARACTERIZATION,
        INTAKE_ARM_FF_CHARACTERIZATION,
        SPINDEXER_FF_CHARACTERIZATION,
        FEEDER_FF_CHARACTERIZATION,
        // Vision calibration
        LIMELIGHT_CALIBRATION
    }

    private final RobotContainer container;

    // Main mode chooser
    private final LoggedDashboardChooser<DesiredMode> modeChooser =
            new LoggedDashboardChooser<>("Auto/Mode");

    // Modular auto configuration choosers
    private final LoggedDashboardChooser<StartSide> modularStartSideChooser =
            new LoggedDashboardChooser<>("Auto/Modular/StartSide");
    private final LoggedDashboardChooser<IntakeLocation> modularFirstIntakeChooser =
            new LoggedDashboardChooser<>("Auto/Modular/FirstIntake");
    private final LoggedDashboardChooser<AutoShootPosition> modularFirstShootChooser =
            new LoggedDashboardChooser<>("Auto/Modular/FirstShoot");
    private final LoggedDashboardChooser<IntakeLocation> modularSecondIntakeChooser =
            new LoggedDashboardChooser<>("Auto/Modular/SecondIntake");
    private final LoggedDashboardChooser<AutoShootPosition> modularSecondShootChooser =
            new LoggedDashboardChooser<>("Auto/Modular/SecondShoot");

    public AutoModeSelector(RobotContainer container) {
        this.container = container;

        // Main mode options
        modeChooser.addDefaultOption("Modular Auto", DesiredMode.MODULAR_AUTO);
        modeChooser.addOption("Do Nothing", DesiredMode.DO_NOTHING);

        // SysId characterization options
        modeChooser.addOption(
                "Drive Wheel Radius Characterization", DesiredMode.WHEEL_RADIUS_CHARACTERIZATION);
        modeChooser.addOption(
                "Drive Simple FF Characterization", DesiredMode.SIMPLE_FF_CHARACTERIZATION);
        modeChooser.addOption(
                "Drive SysId (Quasistatic Forward)", DesiredMode.SYSID_QUASISTATIC_FORWARD);
        modeChooser.addOption(
                "Drive SysId (Quasistatic Reverse)", DesiredMode.SYSID_QUASISTATIC_REVERSE);
        modeChooser.addOption("Drive SysId (Dynamic Forward)", DesiredMode.SYSID_DYNAMIC_FORWARD);
        modeChooser.addOption("Drive SysId (Dynamic Reverse)", DesiredMode.SYSID_DYNAMIC_REVERSE);

        // Shooter characterization options
        modeChooser.addOption("Hood FF Characterization", DesiredMode.HOOD_FF_CHARACTERIZATION);
        modeChooser.addOption(
                "Flywheel FF Characterization", DesiredMode.FLYWHEEL_FF_CHARACTERIZATION);
        modeChooser.addOption("Turret FF Characterization", DesiredMode.TURRET_FF_CHARACTERIZATION);
        modeChooser.addOption(
                "Intake Roller FF Characterization", DesiredMode.INTAKE_ROLLER_FF_CHARACTERIZATION);
        modeChooser.addOption(
                "Intake Arm FF Characterization", DesiredMode.INTAKE_ARM_FF_CHARACTERIZATION);
        modeChooser.addOption(
                "Spindexer FF Characterization", DesiredMode.SPINDEXER_FF_CHARACTERIZATION);
        modeChooser.addOption("Feeder FF Characterization", DesiredMode.FEEDER_FF_CHARACTERIZATION);

        // Vision calibration
        modeChooser.addOption("Limelight Calibration", DesiredMode.LIMELIGHT_CALIBRATION);

        // ==================== Modular Auto Options ====================

        // Starting side
        modularStartSideChooser.addDefaultOption(
                StartSide.LEFT_TRENCH.getDisplayName(), StartSide.LEFT_TRENCH);
        modularStartSideChooser.addOption(
                StartSide.RIGHT_TRENCH.getDisplayName(), StartSide.RIGHT_TRENCH);
        modularStartSideChooser.addOption(StartSide.MIDDLE.getDisplayName(), StartSide.MIDDLE);

        // First intake location (CENTER is default for rush)
        modularFirstIntakeChooser.addDefaultOption(
                IntakeLocation.CENTER.getDisplayName(), IntakeLocation.CENTER);
        modularFirstIntakeChooser.addOption(
                IntakeLocation.DEPOT.getDisplayName(), IntakeLocation.DEPOT);
        modularFirstIntakeChooser.addOption(
                IntakeLocation.OUTPOST.getDisplayName(), IntakeLocation.OUTPOST);
        modularFirstIntakeChooser.addOption(
                IntakeLocation.PRELOAD.getDisplayName(), IntakeLocation.PRELOAD);
        modularFirstIntakeChooser.addOption(
                IntakeLocation.DO_NOTHING.getDisplayName(), IntakeLocation.DO_NOTHING);

        // First shooting position (SHOOT_IN_PLACE is default)
        modularFirstShootChooser.addDefaultOption(
                AutoShootPosition.SHOOT_IN_PLACE.getDisplayName(),
                AutoShootPosition.SHOOT_IN_PLACE);
        modularFirstShootChooser.addOption(
                AutoShootPosition.NEAR.getDisplayName(), AutoShootPosition.NEAR);
        modularFirstShootChooser.addOption(
                AutoShootPosition.FAR.getDisplayName(), AutoShootPosition.FAR);
        modularFirstShootChooser.addOption(
                AutoShootPosition.LEFT.getDisplayName(), AutoShootPosition.LEFT);
        modularFirstShootChooser.addOption(
                AutoShootPosition.RIGHT.getDisplayName(), AutoShootPosition.RIGHT);

        // Second intake location (DEPOT is default)
        modularSecondIntakeChooser.addDefaultOption(
                IntakeLocation.DEPOT.getDisplayName(), IntakeLocation.DEPOT);
        modularSecondIntakeChooser.addOption(
                IntakeLocation.OUTPOST.getDisplayName(), IntakeLocation.OUTPOST);
        modularSecondIntakeChooser.addOption(
                IntakeLocation.CENTER.getDisplayName(), IntakeLocation.CENTER);
        modularSecondIntakeChooser.addOption(
                IntakeLocation.DO_NOTHING.getDisplayName(), IntakeLocation.DO_NOTHING);

        // Second shooting position (SHOOT_IN_PLACE is default)
        modularSecondShootChooser.addDefaultOption(
                AutoShootPosition.SHOOT_IN_PLACE.getDisplayName(),
                AutoShootPosition.SHOOT_IN_PLACE);
        modularSecondShootChooser.addOption(
                AutoShootPosition.NEAR.getDisplayName(), AutoShootPosition.NEAR);
        modularSecondShootChooser.addOption(
                AutoShootPosition.FAR.getDisplayName(), AutoShootPosition.FAR);
        modularSecondShootChooser.addOption(
                AutoShootPosition.LEFT.getDisplayName(), AutoShootPosition.LEFT);
        modularSecondShootChooser.addOption(
                AutoShootPosition.RIGHT.getDisplayName(), AutoShootPosition.RIGHT);
    }

    public LoggedDashboardChooser<DesiredMode> getModeChooser() {
        return modeChooser;
    }

    public Command getAutonomousCommand() {
        DesiredMode selectedMode = modeChooser.get();
        if (selectedMode == null) {
            return Commands.none();
        }

        BooleanSupplier isRedAlliance = () -> container.getRobotState().isRedAlliance();
        var drive = container.getDriveSubsystem();

        // Log selected configuration
        Logger.recordOutput("Auto/SelectedMode", selectedMode.name());

        return switch (selectedMode) {
            case DO_NOTHING -> Commands.none();

            case MODULAR_AUTO -> getModularAutoCommand(isRedAlliance);

                // SysId characterization commands
            case WHEEL_RADIUS_CHARACTERIZATION -> DriveCommands.wheelRadiusCharacterization(drive);
            case SIMPLE_FF_CHARACTERIZATION -> DriveCommands.feedforwardCharacterization(drive);
            case SYSID_QUASISTATIC_FORWARD -> drive.sysIdQuasistatic(
                    SysIdRoutine.Direction.kForward);
            case SYSID_QUASISTATIC_REVERSE -> drive.sysIdQuasistatic(
                    SysIdRoutine.Direction.kReverse);
            case SYSID_DYNAMIC_FORWARD -> drive.sysIdDynamic(SysIdRoutine.Direction.kForward);
            case SYSID_DYNAMIC_REVERSE -> drive.sysIdDynamic(SysIdRoutine.Direction.kReverse);

                // Shooter characterization commands
            case HOOD_FF_CHARACTERIZATION -> ShooterCommands.hoodFeedforwardCharacterization(
                    container.getTurretManager());
            case FLYWHEEL_FF_CHARACTERIZATION -> ShooterCommands
                    .flywheelFeedforwardCharacterization(container.getTurretManager());
            case TURRET_FF_CHARACTERIZATION -> ShooterCommands.turretFeedforwardCharacterization(
                    container.getTurretManager());
            case INTAKE_ROLLER_FF_CHARACTERIZATION -> IntakeCommands
                    .rollerFeedforwardCharacterization(container.getIntake());
            case INTAKE_ARM_FF_CHARACTERIZATION -> IntakeCommands.armFeedforwardCharacterization(
                    container.getIntake());
            case SPINDEXER_FF_CHARACTERIZATION -> SpindexerCommands
                    .wheelFeedforwardCharacterization(container.getSpindexer());
            case FEEDER_FF_CHARACTERIZATION -> SpindexerCommands.feederFeedforwardCharacterization(
                    container.getSpindexer());

                // Vision calibration
            case LIMELIGHT_CALIBRATION -> new LimelightCalibrationCommand(
                    drive, container.getVisionIO(), container.getRobotState());
        };
    }

    /**
     * Build the modular auto command based on dashboard selections.
     *
     * @param isRedAlliance supplier for alliance color
     * @return the modular auto command
     */
    private Command getModularAutoCommand(BooleanSupplier isRedAlliance) {
        StartSide startSide =
                Optional.ofNullable(modularStartSideChooser.get()).orElse(StartSide.LEFT_TRENCH);
        IntakeLocation firstIntake =
                Optional.ofNullable(modularFirstIntakeChooser.get()).orElse(IntakeLocation.CENTER);
        AutoShootPosition firstShoot =
                Optional.ofNullable(modularFirstShootChooser.get())
                        .orElse(AutoShootPosition.SHOOT_IN_PLACE);
        IntakeLocation secondIntake =
                Optional.ofNullable(modularSecondIntakeChooser.get()).orElse(IntakeLocation.DEPOT);
        AutoShootPosition secondShoot =
                Optional.ofNullable(modularSecondShootChooser.get())
                        .orElse(AutoShootPosition.SHOOT_IN_PLACE);

        // Log configuration
        Logger.recordOutput("Auto/ModularConfig/StartSide", startSide.name());
        Logger.recordOutput("Auto/ModularConfig/FirstIntake", firstIntake.name());
        Logger.recordOutput("Auto/ModularConfig/FirstShoot", firstShoot.name());
        Logger.recordOutput("Auto/ModularConfig/SecondIntake", secondIntake.name());
        Logger.recordOutput("Auto/ModularConfig/SecondShoot", secondShoot.name());

        var drive = container.getDriveSubsystem();
        var robotState = container.getRobotState();
        var superstructure = container.getSuperstructure();
        var turretManager = container.getTurretManager();

        // Build the auto using the builder
        return new ModularAutoBuilder(
                        drive, robotState, superstructure, turretManager, isRedAlliance)
                .startSide(startSide)
                .firstIntake(firstIntake)
                .firstShootPos(firstShoot)
                .secondIntake(secondIntake)
                .secondShootPos(secondShoot)
                .build();
    }

    /**
     * Get the starting pose for modular auto based on dashboard selection.
     *
     * @param isRedAlliance supplier for alliance color
     * @return the starting pose
     */
    public Optional<Pose2d> getModularStartPose(BooleanSupplier isRedAlliance) {
        StartSide selected = modularStartSideChooser.get();
        if (selected == null) return Optional.empty();
        return Optional.of(selected.getPose(isRedAlliance.getAsBoolean()));
    }

    // ==================== Accessor Methods for Warmup ====================

    /** Get the currently selected modular auto start side. */
    public StartSide getModularStartSide() {
        return Optional.ofNullable(modularStartSideChooser.get()).orElse(StartSide.LEFT_TRENCH);
    }

    /** Get the currently selected modular auto first intake location. */
    public IntakeLocation getModularFirstIntake() {
        return Optional.ofNullable(modularFirstIntakeChooser.get()).orElse(IntakeLocation.CENTER);
    }

    /** Get the currently selected modular auto first shoot position. */
    public AutoShootPosition getModularFirstShoot() {
        return Optional.ofNullable(modularFirstShootChooser.get())
                .orElse(AutoShootPosition.SHOOT_IN_PLACE);
    }

    /** Get the currently selected modular auto second intake location. */
    public IntakeLocation getModularSecondIntake() {
        return Optional.ofNullable(modularSecondIntakeChooser.get()).orElse(IntakeLocation.DEPOT);
    }

    /** Get the currently selected modular auto second shoot position. */
    public AutoShootPosition getModularSecondShoot() {
        return Optional.ofNullable(modularSecondShootChooser.get())
                .orElse(AutoShootPosition.SHOOT_IN_PLACE);
    }

    /** Check if modular auto is currently selected. */
    public boolean isModularAutoSelected() {
        return modeChooser.get() == DesiredMode.MODULAR_AUTO;
    }

    // ==================== Selector Change Detection ====================

    private DesiredMode latestMode = null;
    private StartSide latestStartSide = null;
    private IntakeLocation latestFirstIntake = null;
    private AutoShootPosition latestFirstShoot = null;
    private IntakeLocation latestSecondIntake = null;
    private AutoShootPosition latestSecondShoot = null;
    private Optional<Alliance> latestAlliance = Optional.empty();

    /**
     * Check if any dashboard selector or alliance color has changed since the last call that
     * returned true. Used during disabled to detect when the auto command needs to be regenerated.
     *
     * @return true if any selector has changed
     */
    public boolean haveSelectionsChanged() {
        DesiredMode mode = modeChooser.get();
        StartSide startSide = getModularStartSide();
        IntakeLocation firstIntake = getModularFirstIntake();
        AutoShootPosition firstShoot = getModularFirstShoot();
        IntakeLocation secondIntake = getModularSecondIntake();
        AutoShootPosition secondShoot = getModularSecondShoot();
        Optional<Alliance> alliance = DriverStation.getAlliance();

        boolean changed =
                mode != latestMode
                        || startSide != latestStartSide
                        || firstIntake != latestFirstIntake
                        || firstShoot != latestFirstShoot
                        || secondIntake != latestSecondIntake
                        || secondShoot != latestSecondShoot
                        || !alliance.equals(latestAlliance);

        if (changed) {
            latestMode = mode;
            latestStartSide = startSide;
            latestFirstIntake = firstIntake;
            latestFirstShoot = firstShoot;
            latestSecondIntake = secondIntake;
            latestSecondShoot = secondShoot;
            latestAlliance = alliance;
        }

        return changed;
    }

    /** Force the next call to haveSelectionsChanged() to return true. */
    public void invalidateCache() {
        latestMode = null;
    }
}
