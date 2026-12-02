package frc.robot.lib.util;

import java.util.Map;
import java.util.TreeMap;

/**
 * A TreeMap-based lookup table that performs linear interpolation between data points. Commonly
 * used for shooter tuning to interpolate flywheel velocities and hood angles based on distance.
 */
public class InterpolatingTreeMap {
    private final TreeMap<Double, Double> map = new TreeMap<>();

    /** Creates an empty InterpolatingTreeMap. */
    public InterpolatingTreeMap() {}

    /**
     * Adds a data point to the map.
     *
     * @param key The key (e.g., distance in meters)
     * @param value The value (e.g., flywheel RPM or hood angle)
     * @return This map for method chaining
     */
    public InterpolatingTreeMap put(double key, double value) {
        map.put(key, value);
        return this;
    }

    /**
     * Gets the interpolated value for a given key.
     *
     * <p>If the key exactly matches a data point, returns that value. If the key is between two
     * data points, linearly interpolates. If the key is outside the range, clamps to the nearest
     * endpoint.
     *
     * @param key The key to look up
     * @return The interpolated value
     */
    public double get(double key) {
        if (map.isEmpty()) {
            return 0.0;
        }

        // Exact match
        Double exactValue = map.get(key);
        if (exactValue != null) {
            return exactValue;
        }

        // Get surrounding entries
        Map.Entry<Double, Double> floor = map.floorEntry(key);
        Map.Entry<Double, Double> ceiling = map.ceilingEntry(key);

        // Clamp to endpoints if outside range
        if (floor == null) {
            return ceiling.getValue();
        }
        if (ceiling == null) {
            return floor.getValue();
        }

        // Linear interpolation
        double t = (key - floor.getKey()) / (ceiling.getKey() - floor.getKey());
        return floor.getValue() + t * (ceiling.getValue() - floor.getValue());
    }

    /**
     * Checks if the map is empty.
     *
     * @return True if the map has no entries
     */
    public boolean isEmpty() {
        return map.isEmpty();
    }

    /**
     * Gets the number of data points in the map.
     *
     * @return The size of the map
     */
    public int size() {
        return map.size();
    }

    /**
     * Clears all data points from the map.
     *
     * @return This map for method chaining
     */
    public InterpolatingTreeMap clear() {
        map.clear();
        return this;
    }

    /**
     * Gets the minimum key in the map.
     *
     * @return The minimum key, or 0.0 if empty
     */
    public double getMinKey() {
        if (map.isEmpty()) {
            return 0.0;
        }
        return map.firstKey();
    }

    /**
     * Gets the maximum key in the map.
     *
     * @return The maximum key, or 0.0 if empty
     */
    public double getMaxKey() {
        if (map.isEmpty()) {
            return 0.0;
        }
        return map.lastKey();
    }

    /**
     * Gets the underlying TreeMap for advanced operations.
     *
     * @return The TreeMap
     */
    public TreeMap<Double, Double> getMap() {
        return map;
    }
}
