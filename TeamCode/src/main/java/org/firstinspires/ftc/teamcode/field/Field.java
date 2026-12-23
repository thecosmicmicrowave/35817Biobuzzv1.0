package org.firstinspires.ftc.teamcode.field;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

/**
 * Field geometry in Pedro coordinates: inches, 0-144 on both axes, origin at the red wall / audience corner,
 * +x toward the blue wall, +y away from the audience, heading 0 = +x, counterclockwise positive.
 * Red is always blue rotated 180 degrees about (72, 72). Poses are the robot center (drivetrain center).
 */
@Configurable
public final class Field {

    public static final double SIZE_IN = 141.5;

    /** Blue cell A (the one that starts up). The only measured cell; the other three are derived. */
    public static double BLUE_CELL_A_X = 84; // 2026-12-12 comp field (home field: 85.75)
    /** 2026-11-30: 92 (was 84). */
    public static double BLUE_CELL_A_Y = 90.0; // comp and home field
    /** Cell B's x minus cell A's (blue; red mirrors it). 0 = both cells share x. */
    public static double BLUE_CELL_B_X_OFFSET = 0; // 2026-12-12 comp field (home field: 0)
    /** Cell B's y moved from its mirror of cell A (blue; red mirrors it). 0 = exact mirror across y = 72. */
    public static double BLUE_CELL_B_Y_OFFSET = 0; // 2026-12-12 comp field (home field: -5)

    /** Teleop cell pick: the robot must cross the hive midline by this much to switch cells. */
    public static double SIDE_SWITCH_DEADBAND_IN = 2.0;

    /** Robot center to each edge, inches (CAD, spec 4.6). Front = intake bumper. */
    public static final double ROBOT_FRONT_IN = 9.70;
    public static final double ROBOT_BACK_IN = 6.87;
    public static final double ROBOT_SIDE_IN = 8.06;

    /**
     * Hive outline (the cells, overhead), approximate (manual 9.6.1). Drawing only: under it the hive is hollow and
     * the robot drives beneath it; only the side rails (BLUE_RAIL_*) touch the floor. Centered on the field
     * (SIZE_IN / 2): the 144 in numbers were 52.5-91.5 by 47.3-96.7.
     */
    public static double FRAME_MIN_X = 52.5 - (144 - SIZE_IN) / 2;
    public static double FRAME_MAX_X = 91.5 - (144 - SIZE_IN) / 2;
    public static double FRAME_MIN_Y = 47.3 - (144 - SIZE_IN) / 2;
    public static double FRAME_MAX_Y = 96.7 - (144 - SIZE_IN) / 2;

    /**
     * Blue hive side rail, the only part of the hive on the floor on our side (Pedro visualizer, 2026-12-03). Red's is
     * this turned 180 degrees about the field center.
     */
    public static double BLUE_RAIL_MIN_X = 93.83554503597337;
    public static double BLUE_RAIL_MAX_X = 96.96394052136479;
    public static double BLUE_RAIL_MIN_Y = 50.48850108243981;
    public static double BLUE_RAIL_MAX_Y = 90.91707251101124;

    /**
     * Blue flowers, rough boxes from the restart slots beside them (not measured): flower 1 on the audience wall, flower
     * 2 on the blue wall. Red's are these turned 180 degrees. Autos drive into them on purpose (drawn paths); only the
     * floor pickup and the live drives keep out.
     */
    public static double BLUE_FLOWER1_MIN_X = 92;
    public static double BLUE_FLOWER1_MAX_X = 97.5;
    public static double BLUE_FLOWER1_MIN_Y = 0;
    public static double BLUE_FLOWER1_MAX_Y = 10;
    public static double BLUE_FLOWER2_MIN_X = 131.5;
    public static double BLUE_FLOWER2_MAX_X = 141.5;
    public static double BLUE_FLOWER2_MIN_Y = 89;
    public static double BLUE_FLOWER2_MAX_Y = 100.5;

    /** The floor pickup and the live drives keep the footprint this far from every obstacle (rails and flowers). */
    public static double OBSTACLE_BORDER_IN = 2;

    /** Obstacles: 0-1 the hive rails (blue, red), 2-5 the flowers (blue 1, blue 2, red 1, red 2). */
    public static final int OBSTACLES = 6;
    /** The first RAILS obstacles are the hive rails. */
    public static final int RAILS = 2;

    public static final int RESTART_SLOTS = 6;
    public static final String[] RESTART_SLOT_NAMES = {
            "right", "right-flower", "left-flower", "top-flower", "bottom-flower", "left"
    };

    /**
     * Blue restart poses. Slot 0 = corner from the CAD edges: left side on the blue wall, back on the far wall.
     * Slots 1-5 are v1 measurements; re-measure them with the new robot.
     */
    private static final Pose[] BLUE_RESTART_POSES = {
            new Pose(SIZE_IN - ROBOT_SIDE_IN, SIZE_IN - ROBOT_BACK_IN, Math.toRadians(-90)),
            new Pose(133, 105.6, Math.toRadians(180)),
            new Pose(133, 84, Math.toRadians(180)),
            new Pose(84, 8, Math.toRadians(90)),
            new Pose(105.4, 8, Math.toRadians(90)),
            new Pose(SIZE_IN - ROBOT_FRONT_IN, 8, Math.toRadians(0)), // left: front bumper flush on the right wall
    };

    private Field() {
    }

    /** Cell B = cell A's x + BLUE_CELL_B_X_OFFSET. Red = 144 - blue. */
    public static double cellX(Alliance alliance, HiveCell cell) {
        double blueX = cell == HiveCell.A ? BLUE_CELL_A_X : BLUE_CELL_A_X + BLUE_CELL_B_X_OFFSET;
        return alliance == Alliance.RED ? SIZE_IN - blueX : blueX;
    }

    /** Cell B = cell A mirrored across y = 72, plus BLUE_CELL_B_Y_OFFSET. Red = 144 - blue. */
    public static double cellY(Alliance alliance, HiveCell cell) {
        double blueY = cell == HiveCell.A ? BLUE_CELL_A_Y : SIZE_IN - BLUE_CELL_A_Y + BLUE_CELL_B_Y_OFFSET;
        return alliance == Alliance.RED ? SIZE_IN - blueY : blueY;
    }

    /**
     * Where the turret aims, inches from the cell (blue field frame; red is mirrored). The cell itself (cellX/cellY)
     * stays the distance goal: shot RPM, hood and flight time come from the distance to the cell, so moving the aim
     * here changes only the turret angle, not the tuned shot table.
     */
    public static double BLUE_AIM_A_X_OFFSET = 0; // 2026-12-12 comp field (home field: -3)
    public static double BLUE_AIM_A_Y_OFFSET = -4; // 2026-12-12 comp field (home field: -7)
    public static double BLUE_AIM_B_X_OFFSET = 0; // comp and home field
    public static double BLUE_AIM_B_Y_OFFSET = 0; // 2026-12-12 comp field (home field: 10)

    /** Aim goal x: the cell plus its BLUE_AIM_*_X_OFFSET. Red = 144 - blue. */
    public static double aimX(Alliance alliance, HiveCell cell) {
        double offset = cell == HiveCell.A ? BLUE_AIM_A_X_OFFSET : BLUE_AIM_B_X_OFFSET;
        double blueX = cellX(Alliance.BLUE, cell) + offset;
        return alliance == Alliance.RED ? SIZE_IN - blueX : blueX;
    }

    /** Aim goal y: the cell plus its BLUE_AIM_*_Y_OFFSET. Red = 144 - blue. */
    public static double aimY(Alliance alliance, HiveCell cell) {
        double offset = cell == HiveCell.A ? BLUE_AIM_A_Y_OFFSET : BLUE_AIM_B_Y_OFFSET;
        double blueY = cellY(Alliance.BLUE, cell) + offset;
        return alliance == Alliance.RED ? SIZE_IN - blueY : blueY;
    }

    /** Rotate 180 degrees about the field center. */
    public static Pose rotate180(Pose pose) {
        return new Pose(SIZE_IN - pose.x(), SIZE_IN - pose.y(), pose.heading() + Math.PI);
    }

    /**
     * Teleop wall reset, front bumper flush on the driver's left wall (blue: the audience wall, facing 270) or right
     * wall (blue: the far wall, facing 90). Only y and heading mean anything; x is 0 (the caller keeps its own x).
     * Red rotated 180 degrees, so left/right stay the red drivers' left/right.
     */
    public static Pose wallResetPose(Alliance alliance, boolean leftWall) {
        Pose blue = leftWall
                ? new Pose(0, ROBOT_FRONT_IN, Math.toRadians(270))
                : new Pose(0, SIZE_IN - ROBOT_FRONT_IN, Math.toRadians(90));
        return forAlliance(alliance, blue);
    }

    /** Blue pose as given, red rotated 180 degrees. */
    public static Pose forAlliance(Alliance alliance, Pose blue) {
        return alliance == Alliance.RED ? rotate180(blue) : blue;
    }

    public static Pose restartPose(Alliance alliance, int slot) {
        return forAlliance(alliance, BLUE_RESTART_POSES[Math.floorMod(slot, RESTART_SLOTS)]);
    }

    public static Pose startPose(Alliance alliance) {
        return restartPose(alliance, 0);
    }

    /** The cell on the robot's side of the hive midline (y = 72). Inside the deadband: keep current. */
    public static HiveCell cellOnSide(Alliance alliance, double robotY, HiveCell current) {
        double mid = SIZE_IN / 2;
        HiveCell upper = cellY(alliance, HiveCell.A) > mid ? HiveCell.A : HiveCell.B;
        if (robotY > mid + SIDE_SWITCH_DEADBAND_IN) {
            return upper;
        }
        if (robotY < mid - SIDE_SWITCH_DEADBAND_IN) {
            return upper.other();
        }
        return current;
    }

    /** Footprint corners at a pose into out: front-left, front-right, back-right, back-left as x, y pairs. */
    public static void footprintCorners(double x, double y, double heading, double[] out) {
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);
        corner(out, 0, x, y, cos, sin, ROBOT_FRONT_IN, ROBOT_SIDE_IN);
        corner(out, 2, x, y, cos, sin, ROBOT_FRONT_IN, -ROBOT_SIDE_IN);
        corner(out, 4, x, y, cos, sin, -ROBOT_BACK_IN, -ROBOT_SIDE_IN);
        corner(out, 6, x, y, cos, sin, -ROBOT_BACK_IN, ROBOT_SIDE_IN);
    }

    private static void corner(double[] out, int index, double x, double y, double cos, double sin,
                               double forward, double left) {
        out[index] = x + forward * cos - left * sin;
        out[index + 1] = y + forward * sin + left * cos;
    }

    /** True if every footprint corner is at least margin inside the walls. For tools, not the loop. */
    public static boolean insideWalls(double x, double y, double heading, double margin) {
        double[] corners = new double[8];
        footprintCorners(x, y, heading, corners);
        for (double value : corners) {
            if (value < margin || value > SIZE_IN - margin) {
                return false;
            }
        }
        return true;
    }

    /**
     * True if the footprint stays margin clear of both hive rails (the only parts of the hive on the floor). For drawn
     * paths, which may go into flowers. Allocation-free.
     */
    public static boolean clearOfFrame(double x, double y, double heading, double margin) {
        return clearOf(x, y, heading, margin, RAILS);
    }

    /**
     * True if the footprint stays OBSTACLE_BORDER_IN clear of every obstacle: both hive rails and all four flowers.
     * For the floor pickup and the live drives. Allocation-free (the planner runs it thousands of times a plan).
     */
    public static boolean clearOfObstacles(double x, double y, double heading) {
        return clearOf(x, y, heading, OBSTACLE_BORDER_IN, OBSTACLES);
    }

    private static boolean clearOf(double x, double y, double heading, double margin, int count) {
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);
        for (int i = 0; i < count; i++) {
            if (footprintOverlapsBox(x, y, cos, sin, obstacle(i, 0) - margin, obstacle(i, 1) + margin,
                    obstacle(i, 2) - margin, obstacle(i, 3) + margin)) {
                return false;
            }
        }
        return true;
    }

    /**
     * Obstacle i's box: k = 0 min x, 1 max x, 2 min y, 3 max y (field inches, no border). Red ones are the blue ones
     * turned 180 degrees about the field center.
     */
    public static double obstacle(int i, int k) {
        int blue = i == 0 || i == 1 ? 0 : (i == 2 || i == 4 ? 1 : 2);
        boolean red = i == 1 || i == 4 || i == 5;
        // Turned 180: min x = SIZE - blue max x, and so on (k ^ 1 swaps min and max).
        return red ? SIZE_IN - blueBox(blue, k ^ 1) : blueBox(blue, k);
    }

    private static double blueBox(int which, int k) {
        switch (which) {
            case 0:
                return k == 0 ? BLUE_RAIL_MIN_X : k == 1 ? BLUE_RAIL_MAX_X : k == 2 ? BLUE_RAIL_MIN_Y : BLUE_RAIL_MAX_Y;
            case 1:
                return k == 0 ? BLUE_FLOWER1_MIN_X : k == 1 ? BLUE_FLOWER1_MAX_X
                        : k == 2 ? BLUE_FLOWER1_MIN_Y : BLUE_FLOWER1_MAX_Y;
            default:
                return k == 0 ? BLUE_FLOWER2_MIN_X : k == 1 ? BLUE_FLOWER2_MAX_X
                        : k == 2 ? BLUE_FLOWER2_MIN_Y : BLUE_FLOWER2_MAX_Y;
        }
    }

    /**
     * The robot footprint at (x, y) facing (cos, sin) overlaps the upright box (separating axes: the box's two and the
     * robot's two). Touching is not overlapping.
     */
    public static boolean footprintOverlapsBox(double x, double y, double cos, double sin, double minX, double maxX,
                                               double minY, double maxY) {
        double halfLength = (ROBOT_FRONT_IN + ROBOT_BACK_IN) / 2;
        double offset = (ROBOT_FRONT_IN - ROBOT_BACK_IN) / 2; // footprint center ahead of the robot center
        double fx = x + offset * cos;
        double fy = y + offset * sin;
        double ac = Math.abs(cos);
        double as = Math.abs(sin);
        double rx = halfLength * ac + ROBOT_SIDE_IN * as;
        if (fx + rx <= minX || fx - rx >= maxX) {
            return false;
        }
        double ry = halfLength * as + ROBOT_SIDE_IN * ac;
        if (fy + ry <= minY || fy - ry >= maxY) {
            return false;
        }
        double hx = (maxX - minX) / 2;
        double hy = (maxY - minY) / 2;
        double dx = (minX + maxX) / 2 - fx;
        double dy = (minY + maxY) / 2 - fy;
        if (Math.abs(dx * cos + dy * sin) >= halfLength + hx * ac + hy * as) {
            return false;
        }
        return Math.abs(-dx * sin + dy * cos) < ROBOT_SIDE_IN + hx * as + hy * ac;
    }

    /** Distance from (x, y) to obstacle i's box (no border), inches; 0 inside. */
    public static double distanceToObstacle(int i, double x, double y) {
        double dx = Math.max(Math.max(obstacle(i, 0) - x, x - obstacle(i, 1)), 0);
        double dy = Math.max(Math.max(obstacle(i, 2) - y, y - obstacle(i, 3)), 0);
        return Math.hypot(dx, dy);
    }
}
