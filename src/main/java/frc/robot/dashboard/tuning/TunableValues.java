package frc.robot.dashboard.tuning;

import frc.robot.dashboard.DashboardConstants;
import frc.robot.util.LoggedTunableNumber;

/**
 * Container for tunable values used during development and testing.
 *
 * <p>Uses LoggedTunableNumber so values are only published to NetworkTables when tuning mode is
 * enabled in Constants. Only includes tunables for currently active subsystems.
 */
public final class TunableValues {

    // ==================== Drive Tunables ====================
    public static final LoggedTunableNumber headingKp =
            new LoggedTunableNumber(
                    "Drive/HeadingKp", DashboardConstants.DriveTuning.DEFAULT_HEADING_KP);
    public static final LoggedTunableNumber headingKd =
            new LoggedTunableNumber(
                    "Drive/HeadingKd", DashboardConstants.DriveTuning.DEFAULT_HEADING_KD);

    // ==================== Shot Tuning ====================
    public static final LoggedTunableNumber shotTuningEnabled =
            new LoggedTunableNumber("ShotTuning/Enabled", 0.0);
    public static final LoggedTunableNumber shotTuningFlywheelRPM =
            new LoggedTunableNumber("ShotTuning/FlywheelRPM", 3500.0);
    public static final LoggedTunableNumber shotTuningHoodAngleDeg =
            new LoggedTunableNumber("ShotTuning/HoodAngleDeg", 45.0);

    private TunableValues() {}
}
