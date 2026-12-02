package frc.robot.lib.zones;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import java.util.function.Supplier;

/**
 * A rectangular zone defined by minimum and maximum x and y coordinates.
 *
 * <p>The rectangle is axis-aligned (not rotated). A point is inside the zone if its x coordinate is
 * between minX and maxX AND its y coordinate is between minY and maxY.
 */
public class RectangleZone implements Zone {

    private final double minX;
    private final double maxX;
    private final double minY;
    private final double maxY;

    /**
     * Creates a new rectangular zone from bounding coordinates.
     *
     * @param minX Minimum x coordinate (left edge)
     * @param maxX Maximum x coordinate (right edge)
     * @param minY Minimum y coordinate (bottom edge)
     * @param maxY Maximum y coordinate (top edge)
     */
    public RectangleZone(double minX, double maxX, double minY, double maxY) {
        this.minX = Math.min(minX, maxX);
        this.maxX = Math.max(minX, maxX);
        this.minY = Math.min(minY, maxY);
        this.maxY = Math.max(minY, maxY);
    }

    /**
     * Creates a new rectangular zone from two corner points.
     *
     * @param corner1 First corner of the rectangle
     * @param corner2 Opposite corner of the rectangle
     */
    public RectangleZone(Translation2d corner1, Translation2d corner2) {
        this(corner1.getX(), corner2.getX(), corner1.getY(), corner2.getY());
    }

    /**
     * Creates a rectangular zone centered at a point with given dimensions.
     *
     * @param center Center of the rectangle
     * @param width Width of the rectangle (x dimension)
     * @param height Height of the rectangle (y dimension)
     * @return A new RectangleZone
     */
    public static RectangleZone fromCenterAndSize(
            Translation2d center, double width, double height) {
        double halfWidth = width / 2.0;
        double halfHeight = height / 2.0;
        return new RectangleZone(
                center.getX() - halfWidth,
                center.getX() + halfWidth,
                center.getY() - halfHeight,
                center.getY() + halfHeight);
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
        double x = position.getX();
        double y = position.getY();
        return x >= minX && x <= maxX && y >= minY && y <= maxY;
    }

    /**
     * Gets the minimum x coordinate.
     *
     * @return The left edge x coordinate
     */
    public double getMinX() {
        return minX;
    }

    /**
     * Gets the maximum x coordinate.
     *
     * @return The right edge x coordinate
     */
    public double getMaxX() {
        return maxX;
    }

    /**
     * Gets the minimum y coordinate.
     *
     * @return The bottom edge y coordinate
     */
    public double getMinY() {
        return minY;
    }

    /**
     * Gets the maximum y coordinate.
     *
     * @return The top edge y coordinate
     */
    public double getMaxY() {
        return maxY;
    }

    /**
     * Gets the width of this rectangle.
     *
     * @return The width in meters
     */
    public double getWidth() {
        return maxX - minX;
    }

    /**
     * Gets the height of this rectangle.
     *
     * @return The height in meters
     */
    public double getHeight() {
        return maxY - minY;
    }

    /**
     * Gets the center of this rectangle.
     *
     * @return The center point
     */
    public Translation2d getCenter() {
        return new Translation2d((minX + maxX) / 2.0, (minY + maxY) / 2.0);
    }
}
