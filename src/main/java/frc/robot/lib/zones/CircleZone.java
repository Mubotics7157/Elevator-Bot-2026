package frc.robot.lib.zones;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import java.util.function.Supplier;

/**
 * A circular zone defined by a center point and radius.
 *
 * <p>A point is considered inside the zone if its distance from the center is less than or equal to
 * the radius.
 */
public class CircleZone implements Zone {

    private final Translation2d center;
    private final double radiusMeters;

    /**
     * Creates a new circular zone.
     *
     * @param center The center of the circle in field coordinates
     * @param radiusMeters The radius of the circle in meters
     */
    public CircleZone(Translation2d center, double radiusMeters) {
        this.center = center;
        this.radiusMeters = radiusMeters;
    }

    /**
     * Creates a new circular zone from x, y coordinates.
     *
     * @param centerX The x coordinate of the center in meters
     * @param centerY The y coordinate of the center in meters
     * @param radiusMeters The radius of the circle in meters
     */
    public CircleZone(double centerX, double centerY, double radiusMeters) {
        this(new Translation2d(centerX, centerY), radiusMeters);
    }

    @Override
    public Trigger contains(Supplier<Translation2d> positionSupplier) {
        return new Trigger(() -> containsPoint(positionSupplier.get()));
    }

    @Override
    public boolean containsPoint(Translation2d position) {
        if (position == null) {
            return false;
        }
        return position.getDistance(center) <= radiusMeters;
    }

    /**
     * Gets the center of this circle.
     *
     * @return The center point
     */
    public Translation2d getCenter() {
        return center;
    }

    /**
     * Gets the radius of this circle.
     *
     * @return The radius in meters
     */
    public double getRadiusMeters() {
        return radiusMeters;
    }
}
