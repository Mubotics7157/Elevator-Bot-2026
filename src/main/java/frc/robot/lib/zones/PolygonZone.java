package frc.robot.lib.zones;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import java.util.Arrays;
import java.util.List;
import java.util.function.Supplier;

/**
 * A polygonal zone defined by a list of vertices.
 *
 * <p>Uses the ray casting algorithm to determine if a point is inside the polygon. The polygon can
 * be convex or concave. Vertices should be provided in order (clockwise or counter-clockwise).
 */
public class PolygonZone implements Zone {

    private final Translation2d[] vertices;

    /**
     * Creates a new polygon zone from an array of vertices.
     *
     * @param vertices The vertices of the polygon in order (must have at least 3 vertices)
     * @throws IllegalArgumentException if fewer than 3 vertices are provided
     */
    public PolygonZone(Translation2d... vertices) {
        if (vertices.length < 3) {
            throw new IllegalArgumentException("Polygon must have at least 3 vertices");
        }
        this.vertices = Arrays.copyOf(vertices, vertices.length);
    }

    /**
     * Creates a new polygon zone from a list of vertices.
     *
     * @param vertices The vertices of the polygon in order (must have at least 3 vertices)
     * @throws IllegalArgumentException if fewer than 3 vertices are provided
     */
    public PolygonZone(List<Translation2d> vertices) {
        this(vertices.toArray(new Translation2d[0]));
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
        return isPointInPolygon(position.getX(), position.getY());
    }

    /**
     * Ray casting algorithm to determine if a point is inside the polygon.
     *
     * <p>Casts a horizontal ray from the point to the right and counts how many polygon edges it
     * intersects. If odd, the point is inside; if even, outside.
     */
    private boolean isPointInPolygon(double x, double y) {
        boolean inside = false;
        int n = vertices.length;

        for (int i = 0, j = n - 1; i < n; j = i++) {
            double xi = vertices[i].getX();
            double yi = vertices[i].getY();
            double xj = vertices[j].getX();
            double yj = vertices[j].getY();

            // Check if the ray from (x, y) going right intersects edge (i, j)
            boolean intersects =
                    ((yi > y) != (yj > y)) && (x < (xj - xi) * (y - yi) / (yj - yi) + xi);

            if (intersects) {
                inside = !inside;
            }
        }

        return inside;
    }

    /**
     * Gets a copy of the vertices array.
     *
     * @return Copy of the vertices
     */
    public Translation2d[] getVertices() {
        return Arrays.copyOf(vertices, vertices.length);
    }

    /**
     * Gets the number of vertices in this polygon.
     *
     * @return The vertex count
     */
    public int getVertexCount() {
        return vertices.length;
    }
}
