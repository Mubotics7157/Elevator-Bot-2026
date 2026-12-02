package frc.robot.lib.zones;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import java.util.function.Supplier;

/**
 * Interface representing a zone on the field. Zones can be primitive shapes (circles, rectangles,
 * polygons) or composite zones formed by set operations.
 *
 * <p>Inspired by Team 4481 Rembrandts' zone system for the 2026 Rebuilt game.
 *
 * @see <a href="https://www.chiefdelphi.com/t/frc-4481-team-rembrandts-2025-build-thread/474207">
 *     Team 4481 Build Thread</a>
 */
public interface Zone {

    /**
     * Creates a Trigger that activates when the given position is within this zone.
     *
     * @param positionSupplier Supplier for the position to check (typically robot center or a
     *     mechanism position)
     * @return Trigger that is true when the position is inside the zone
     */
    Trigger contains(Supplier<Translation2d> positionSupplier);

    /**
     * Checks if a specific position is within this zone.
     *
     * @param position The position to check
     * @return True if the position is inside the zone
     */
    boolean containsPoint(Translation2d position);

    // ==================== Set Operations ====================

    /**
     * Creates a new zone representing the union of this zone and another. A point is in the union
     * if it is in either zone.
     *
     * @param other The zone to union with
     * @return A new CompositeZone representing this OR other
     */
    default Zone union(Zone other) {
        return new CompositeZone(this, other, CompositeZone.Operation.UNION);
    }

    /**
     * Creates a new zone representing the intersection of this zone and another. A point is in the
     * intersection if it is in both zones.
     *
     * @param other The zone to intersect with
     * @return A new CompositeZone representing this AND other
     */
    default Zone intersection(Zone other) {
        return new CompositeZone(this, other, CompositeZone.Operation.INTERSECTION);
    }

    /**
     * Creates a new zone representing this zone minus another. A point is in the difference if it
     * is in this zone but not in the other zone.
     *
     * @param other The zone to subtract
     * @return A new CompositeZone representing this AND NOT other
     */
    default Zone difference(Zone other) {
        return new CompositeZone(this, other, CompositeZone.Operation.DIFFERENCE);
    }

    /**
     * Creates a new zone representing the complement of this zone. A point is in the complement if
     * it is NOT in this zone.
     *
     * @return A new CompositeZone representing NOT this
     */
    default Zone complement() {
        return new CompositeZone(this, null, CompositeZone.Operation.COMPLEMENT);
    }
}
