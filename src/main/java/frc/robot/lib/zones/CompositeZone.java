package frc.robot.lib.zones;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import java.util.function.Supplier;

/**
 * A composite zone formed by applying set operations to other zones.
 *
 * <p>Supports the following operations:
 *
 * <ul>
 *   <li>UNION: A point is in the zone if it's in zone A OR zone B
 *   <li>INTERSECTION: A point is in the zone if it's in zone A AND zone B
 *   <li>DIFFERENCE: A point is in the zone if it's in zone A AND NOT in zone B
 *   <li>COMPLEMENT: A point is in the zone if it's NOT in zone A
 * </ul>
 *
 * <p>Since CompositeZone implements Zone, composite zones can be chained to create complex field
 * regions from simple primitives.
 *
 * @see Zone
 */
public class CompositeZone implements Zone {

    /** Set operations for combining zones. */
    public enum Operation {
        /** A OR B - point is in either zone */
        UNION,
        /** A AND B - point is in both zones */
        INTERSECTION,
        /** A AND NOT B - point is in A but not in B */
        DIFFERENCE,
        /** NOT A - point is not in A */
        COMPLEMENT
    }

    private final Zone zoneA;
    private final Zone zoneB; // May be null for COMPLEMENT
    private final Operation operation;

    /**
     * Creates a new composite zone from two zones and an operation.
     *
     * @param zoneA The first zone
     * @param zoneB The second zone (may be null for COMPLEMENT operation)
     * @param operation The set operation to apply
     */
    public CompositeZone(Zone zoneA, Zone zoneB, Operation operation) {
        this.zoneA = zoneA;
        this.zoneB = zoneB;
        this.operation = operation;

        // Validate that zoneB is provided for binary operations
        if (operation != Operation.COMPLEMENT && zoneB == null) {
            throw new IllegalArgumentException(
                    "Zone B is required for " + operation + " operation");
        }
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

        boolean inA = zoneA.containsPoint(position);
        boolean inB = zoneB != null && zoneB.containsPoint(position);

        return switch (operation) {
            case UNION -> inA || inB;
            case INTERSECTION -> inA && inB;
            case DIFFERENCE -> inA && !inB;
            case COMPLEMENT -> !inA;
        };
    }

    /**
     * Gets the first zone (zone A).
     *
     * @return Zone A
     */
    public Zone getZoneA() {
        return zoneA;
    }

    /**
     * Gets the second zone (zone B).
     *
     * @return Zone B (may be null for COMPLEMENT)
     */
    public Zone getZoneB() {
        return zoneB;
    }

    /**
     * Gets the operation used in this composite zone.
     *
     * @return The set operation
     */
    public Operation getOperation() {
        return operation;
    }
}
