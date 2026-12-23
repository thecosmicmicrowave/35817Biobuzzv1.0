package org.firstinspires.ftc.teamcode.field;

/**
 * Tests: move the floor obstacles (hive rails, flowers) off the field so a planner test about coverage, curvature or
 * staging runs on open floor, or put back the real ones. Save first and restore after, as with any @Configurable.
 */
public final class FieldObstacles {

    private FieldObstacles() {
    }

    /** Every obstacle value (and the border), to give back to restore(). */
    public static double[] save() {
        return new double[] {
                Field.BLUE_RAIL_MIN_X, Field.BLUE_RAIL_MAX_X, Field.BLUE_RAIL_MIN_Y, Field.BLUE_RAIL_MAX_Y,
                Field.BLUE_FLOWER1_MIN_X, Field.BLUE_FLOWER1_MAX_X, Field.BLUE_FLOWER1_MIN_Y, Field.BLUE_FLOWER1_MAX_Y,
                Field.BLUE_FLOWER2_MIN_X, Field.BLUE_FLOWER2_MAX_X, Field.BLUE_FLOWER2_MIN_Y, Field.BLUE_FLOWER2_MAX_Y,
                Field.OBSTACLE_BORDER_IN,
        };
    }

    public static void restore(double[] v) {
        set(v);
    }

    /** Saves, then moves every obstacle far off the field. Returns the saved values. */
    public static double[] openFloor() {
        double[] saved = save();
        double off = -1000;
        set(new double[] {off, off + 1, off, off + 1, off, off + 1, off, off + 1, off, off + 1, off, off + 1,
                saved[12]});
        return saved;
    }

    /** The real obstacles, as in Field (2026-12-03), with a 2 in border. */
    public static void useDefaults() {
        set(new double[] {93.83554503597337, 96.96394052136479, 50.48850108243981, 90.91707251101124,
                92, 97.5, 0, 10, 131.5, 141.5, 89, 100.5, 2});
    }

    private static void set(double[] v) {
        Field.BLUE_RAIL_MIN_X = v[0];
        Field.BLUE_RAIL_MAX_X = v[1];
        Field.BLUE_RAIL_MIN_Y = v[2];
        Field.BLUE_RAIL_MAX_Y = v[3];
        Field.BLUE_FLOWER1_MIN_X = v[4];
        Field.BLUE_FLOWER1_MAX_X = v[5];
        Field.BLUE_FLOWER1_MIN_Y = v[6];
        Field.BLUE_FLOWER1_MAX_Y = v[7];
        Field.BLUE_FLOWER2_MIN_X = v[8];
        Field.BLUE_FLOWER2_MAX_X = v[9];
        Field.BLUE_FLOWER2_MIN_Y = v[10];
        Field.BLUE_FLOWER2_MAX_Y = v[11];
        Field.OBSTACLE_BORDER_IN = v[12];
    }
}
