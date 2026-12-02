package frc.robot.lib.zones;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.lib.util.FieldConstants;
import frc.robot.lib.util.FieldConstants.LeftTrench;
import frc.robot.lib.util.FieldConstants.LinesHorizontal;
import frc.robot.lib.util.FieldConstants.LinesVertical;
import frc.robot.lib.util.FieldConstants.RightTrench;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

/**
 * Defines field zones for the 2026 Rebuilt game. Zones can be used with triggers to automatically
 * perform actions when the robot enters specific areas.
 *
 * <p>The trench zones require the hood to retract to fit under the low ceiling. Use {@link
 * #getAllianceTrenchZone(BooleanSupplier)} to get the appropriate zone for the current alliance.
 *
 * <p>Inspired by Team 4481 Rembrandts' zone system.
 *
 * @see Zone
 */
public final class FieldZones {

    private FieldZones() {} // Utility class

    // ==================== Trench Zone Definitions ====================

    // Trench depth extends from the field wall toward the hub center.
    // The trench opening is where the robot needs to duck to fit under.
    // We add a margin to ensure the robot enters the zone before reaching the trench.
    private static final double TRENCH_ENTRY_MARGIN_METERS = 2; // 0.5

    // Left trench on blue alliance side (high Y values, near field wall at Y = fieldWidth)
    // Extends from the wall (fieldWidth) inward by the trench depth
    private static final Zone BLUE_LEFT_TRENCH =
            new RectangleZone(
                    LinesVertical.hubCenter - LeftTrench.width / 2 - TRENCH_ENTRY_MARGIN_METERS,
                    LinesVertical.hubCenter + LeftTrench.width / 2 + TRENCH_ENTRY_MARGIN_METERS,
                    LinesHorizontal.leftTrenchOpenEnd - TRENCH_ENTRY_MARGIN_METERS,
                    FieldConstants.fieldWidth);

    // Right trench on blue alliance side (low Y values, near field wall at Y = 0)
    // Extends from the wall (Y = 0) inward by the trench depth
    private static final Zone BLUE_RIGHT_TRENCH =
            new RectangleZone(
                    LinesVertical.hubCenter - RightTrench.width / 2 - TRENCH_ENTRY_MARGIN_METERS,
                    LinesVertical.hubCenter + RightTrench.width / 2 + TRENCH_ENTRY_MARGIN_METERS,
                    0,
                    LinesHorizontal.rightTrenchOpenStart + TRENCH_ENTRY_MARGIN_METERS);

    // Left trench on red alliance side (opposite end of field)
    private static final Zone RED_LEFT_TRENCH =
            new RectangleZone(
                    LinesVertical.oppHubCenter - LeftTrench.width / 2 - TRENCH_ENTRY_MARGIN_METERS,
                    LinesVertical.oppHubCenter + LeftTrench.width / 2 + TRENCH_ENTRY_MARGIN_METERS,
                    LinesHorizontal.leftTrenchOpenEnd - TRENCH_ENTRY_MARGIN_METERS,
                    FieldConstants.fieldWidth);

    // Right trench on red alliance side (opposite end of field)
    private static final Zone RED_RIGHT_TRENCH =
            new RectangleZone(
                    LinesVertical.oppHubCenter - RightTrench.width / 2 - TRENCH_ENTRY_MARGIN_METERS,
                    LinesVertical.oppHubCenter + RightTrench.width / 2 + TRENCH_ENTRY_MARGIN_METERS,
                    0,
                    LinesHorizontal.rightTrenchOpenStart + TRENCH_ENTRY_MARGIN_METERS);

    // Combined trench zones per alliance
    private static final Zone BLUE_ALLIANCE_TRENCHES = BLUE_LEFT_TRENCH.union(BLUE_RIGHT_TRENCH);
    private static final Zone RED_ALLIANCE_TRENCHES = RED_LEFT_TRENCH.union(RED_RIGHT_TRENCH);

    // All trenches combined (for use when alliance-agnostic detection is needed)
    private static final Zone ALL_TRENCHES = BLUE_ALLIANCE_TRENCHES.union(RED_ALLIANCE_TRENCHES);

    // ==================== Public Zone Accessors ====================

    /**
     * Gets the left trench zone for the blue alliance.
     *
     * @return The blue alliance left trench zone
     */
    public static Zone getBlueLeftTrench() {
        return BLUE_LEFT_TRENCH;
    }

    /**
     * Gets the right trench zone for the blue alliance.
     *
     * @return The blue alliance right trench zone
     */
    public static Zone getBlueRightTrench() {
        return BLUE_RIGHT_TRENCH;
    }

    /**
     * Gets the left trench zone for the red alliance.
     *
     * @return The red alliance left trench zone
     */
    public static Zone getRedLeftTrench() {
        return RED_LEFT_TRENCH;
    }

    /**
     * Gets the right trench zone for the red alliance.
     *
     * @return The red alliance right trench zone
     */
    public static Zone getRedRightTrench() {
        return RED_RIGHT_TRENCH;
    }

    /**
     * Gets all trench zones for the blue alliance (left and right combined).
     *
     * @return Union of blue alliance trenches
     */
    public static Zone getBlueAllianceTrenches() {
        return BLUE_ALLIANCE_TRENCHES;
    }

    /**
     * Gets all trench zones for the red alliance (left and right combined).
     *
     * @return Union of red alliance trenches
     */
    public static Zone getRedAllianceTrenches() {
        return RED_ALLIANCE_TRENCHES;
    }

    /**
     * Gets all trench zones on the field (both alliances).
     *
     * @return Union of all trench zones
     */
    public static Zone getAllTrenches() {
        return ALL_TRENCHES;
    }

    // ==================== Alliance-Aware Zone Access ====================

    /**
     * Gets the trench zone for the current alliance. This should be used when binding triggers in
     * RobotContainer.
     *
     * @param isRedAlliance Supplier that returns true if on red alliance
     * @return The appropriate trench zone for the alliance
     */
    public static Zone getAllianceTrenchZone(BooleanSupplier isRedAlliance) {
        // Create a dynamic zone that checks alliance at runtime
        return new AllianceAwareZone(RED_ALLIANCE_TRENCHES, BLUE_ALLIANCE_TRENCHES, isRedAlliance);
    }

    /**
     * Creates a trigger that activates when the robot is in any trench zone on the field.
     *
     * <p>This triggers for ALL trenches regardless of alliance, since a robot may need to traverse
     * any trench during a match and must always retract the hood to fit.
     *
     * @param positionSupplier Supplier for the robot position
     * @param isRedAlliance Supplier that returns true if on red alliance (unused, kept for API
     *     consistency)
     * @return Trigger that activates when in any trench zone
     */
    public static Trigger createTrenchTrigger(
            Supplier<Translation2d> positionSupplier, BooleanSupplier isRedAlliance) {
        return ALL_TRENCHES.contains(positionSupplier);
    }

    // Pre-built static zone boundary arrays (never change at runtime)
    private static final Translation2d[] BLUE_LEFT_TRENCH_CORNERS;
    private static final Translation2d[] BLUE_RIGHT_TRENCH_CORNERS;
    private static final Translation2d[] RED_LEFT_TRENCH_CORNERS;
    private static final Translation2d[] RED_RIGHT_TRENCH_CORNERS;
    private static boolean zoneBoundariesLogged = false;

    static {
        RectangleZone bl = (RectangleZone) BLUE_LEFT_TRENCH;
        BLUE_LEFT_TRENCH_CORNERS =
                new Translation2d[] {
                    new Translation2d(bl.getMinX(), bl.getMinY()),
                    new Translation2d(bl.getMaxX(), bl.getMinY()),
                    new Translation2d(bl.getMaxX(), bl.getMaxY()),
                    new Translation2d(bl.getMinX(), bl.getMaxY())
                };
        RectangleZone br = (RectangleZone) BLUE_RIGHT_TRENCH;
        BLUE_RIGHT_TRENCH_CORNERS =
                new Translation2d[] {
                    new Translation2d(br.getMinX(), br.getMinY()),
                    new Translation2d(br.getMaxX(), br.getMinY()),
                    new Translation2d(br.getMaxX(), br.getMaxY()),
                    new Translation2d(br.getMinX(), br.getMaxY())
                };
        RectangleZone rl = (RectangleZone) RED_LEFT_TRENCH;
        RED_LEFT_TRENCH_CORNERS =
                new Translation2d[] {
                    new Translation2d(rl.getMinX(), rl.getMinY()),
                    new Translation2d(rl.getMaxX(), rl.getMinY()),
                    new Translation2d(rl.getMaxX(), rl.getMaxY()),
                    new Translation2d(rl.getMinX(), rl.getMaxY())
                };
        RectangleZone rr = (RectangleZone) RED_RIGHT_TRENCH;
        RED_RIGHT_TRENCH_CORNERS =
                new Translation2d[] {
                    new Translation2d(rr.getMinX(), rr.getMinY()),
                    new Translation2d(rr.getMaxX(), rr.getMinY()),
                    new Translation2d(rr.getMaxX(), rr.getMaxY()),
                    new Translation2d(rr.getMinX(), rr.getMaxY())
                };
    }

    /**
     * Logs trench zone boundaries and current robot position for debugging. Call this periodically
     * to visualize the trench zones in AdvantageScope.
     *
     * @param robotPosition Current robot position
     */
    public static void logZoneDebugInfo(Translation2d robotPosition) {
        // Log robot position
        Logger.recordOutput("Zones/RobotPosition", robotPosition);

        // Log static zone boundaries only once (they never change)
        if (!zoneBoundariesLogged) {
            Logger.recordOutput("Zones/BlueLeftTrench", BLUE_LEFT_TRENCH_CORNERS);
            Logger.recordOutput("Zones/BlueRightTrench", BLUE_RIGHT_TRENCH_CORNERS);
            Logger.recordOutput("Zones/RedLeftTrench", RED_LEFT_TRENCH_CORNERS);
            Logger.recordOutput("Zones/RedRightTrench", RED_RIGHT_TRENCH_CORNERS);
            zoneBoundariesLogged = true;
        }

        // Log containment check results
        boolean inBlueLeft = BLUE_LEFT_TRENCH.containsPoint(robotPosition);
        boolean inBlueRight = BLUE_RIGHT_TRENCH.containsPoint(robotPosition);
        boolean inRedLeft = RED_LEFT_TRENCH.containsPoint(robotPosition);
        boolean inRedRight = RED_RIGHT_TRENCH.containsPoint(robotPosition);

        Logger.recordOutput("Zones/InBlueLeftTrench", inBlueLeft);
        Logger.recordOutput("Zones/InBlueRightTrench", inBlueRight);
        Logger.recordOutput("Zones/InRedLeftTrench", inRedLeft);
        Logger.recordOutput("Zones/InRedRightTrench", inRedRight);
        Logger.recordOutput(
                "Zones/InAnyTrench", inBlueLeft || inBlueRight || inRedLeft || inRedRight);
    }

    // ==================== Alliance-Aware Zone Implementation ====================

    /**
     * A zone that dynamically selects between two zones based on alliance color. This allows the
     * same trigger binding to work correctly regardless of alliance.
     */
    private static class AllianceAwareZone implements Zone {
        private final Zone redZone;
        private final Zone blueZone;
        private final BooleanSupplier isRedAlliance;

        AllianceAwareZone(Zone redZone, Zone blueZone, BooleanSupplier isRedAlliance) {
            this.redZone = redZone;
            this.blueZone = blueZone;
            this.isRedAlliance = isRedAlliance;
        }

        @Override
        public Trigger contains(Supplier<Translation2d> positionSupplier) {
            return new Trigger(
                    () -> {
                        Zone activeZone = isRedAlliance.getAsBoolean() ? redZone : blueZone;
                        return activeZone.containsPoint(positionSupplier.get());
                    });
        }

        @Override
        public boolean containsPoint(Translation2d position) {
            Zone activeZone = isRedAlliance.getAsBoolean() ? redZone : blueZone;
            return activeZone.containsPoint(position);
        }
    }
}
