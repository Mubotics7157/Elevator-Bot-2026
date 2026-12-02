package frc.robot.auto;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.RobotContainer;
import frc.robot.commands.DriveCommands;
import frc.robot.commands.VisionCalibrationCommand;
import java.util.Optional;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/** Selects generic drive characterization commands and a safe do-nothing autonomous. */
public class AutoModeSelector {
    public enum DesiredMode {
        DO_NOTHING,
        WHEEL_RADIUS_CHARACTERIZATION,
        SIMPLE_FF_CHARACTERIZATION,
        SYSID_QUASISTATIC_FORWARD,
        SYSID_QUASISTATIC_REVERSE,
        SYSID_DYNAMIC_FORWARD,
        SYSID_DYNAMIC_REVERSE,
        VISION_CALIBRATION
    }

    private final RobotContainer container;
    private final LoggedDashboardChooser<DesiredMode> modeChooser =
            new LoggedDashboardChooser<>("Auto/Mode");
    private DesiredMode lastMode;

    public AutoModeSelector(RobotContainer container) {
        this.container = container;
        modeChooser.addDefaultOption("Do Nothing", DesiredMode.DO_NOTHING);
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
        modeChooser.addOption("Vision Calibration", DesiredMode.VISION_CALIBRATION);
    }

    public LoggedDashboardChooser<DesiredMode> getModeChooser() {
        return modeChooser;
    }

    public Command getAutonomousCommand() {
        DesiredMode selected = modeChooser.get();
        if (selected == null) {
            selected = DesiredMode.DO_NOTHING;
        }
        Logger.recordOutput("Auto/SelectedMode", selected.name());
        var drive = container.getDriveSubsystem();
        return switch (selected) {
            case DO_NOTHING -> Commands.none();
            case WHEEL_RADIUS_CHARACTERIZATION -> DriveCommands.wheelRadiusCharacterization(drive);
            case SIMPLE_FF_CHARACTERIZATION -> DriveCommands.feedforwardCharacterization(drive);
            case SYSID_QUASISTATIC_FORWARD -> drive.sysIdQuasistatic(
                    SysIdRoutine.Direction.kForward);
            case SYSID_QUASISTATIC_REVERSE -> drive.sysIdQuasistatic(
                    SysIdRoutine.Direction.kReverse);
            case SYSID_DYNAMIC_FORWARD -> drive.sysIdDynamic(SysIdRoutine.Direction.kForward);
            case SYSID_DYNAMIC_REVERSE -> drive.sysIdDynamic(SysIdRoutine.Direction.kReverse);
            case VISION_CALIBRATION -> new VisionCalibrationCommand(
                    drive, container.getVisionIO(), container.getRobotState());
        };
    }

    /** This template has no field-specific auto start pose configured. */
    public Optional<Pose2d> getStartingPose() {
        return Optional.empty();
    }

    public boolean haveSelectionsChanged() {
        DesiredMode mode = modeChooser.get();
        if (mode == lastMode) {
            return false;
        }
        lastMode = mode;
        return true;
    }

    public void invalidateCache() {
        lastMode = null;
    }
}
