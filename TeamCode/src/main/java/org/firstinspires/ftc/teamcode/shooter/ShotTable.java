package org.firstinspires.ftc.teamcode.shooter;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.field.HiveCell;
import org.firstinspires.ftc.teamcode.util.LinearTable;
import org.firstinspires.ftc.teamcode.util.PolyFit;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * Shot tables keyed by distance (inches) from the turret to the aim point, built from robot spots (POINTS).
 * RPM and hood come from Shot Tuner; flight time from slow-mo video (spec 5.4).
 */
@Configurable
public final class ShotTable {

    /** Scales the whole RPM table. 0.95 = every shot 5% slower. */
    public static double RPM_SCALE = 1.0;

    /**
     * How RPM follows distance. 0 = straight lines between the tuned points (passes through every point, noise
     * included). 1 = least-squares straight line through all of them (averages the noise out; use once there are
     * about 8+ points). 2 = least-squares quadratic (only if the line's misses show a clear bend). Past the tuned
     * distances the value clamps to the end, whichever mode. Falls back to 0 when there are too few points.
     */
    public static int RPM_FIT_DEGREE = 0; // 2026-12-02: points every 5 in, all scoring; lines hit each one exactly

    /** Same as RPM_FIT_DEGREE, for the hood. 0: the hood sits at its 0.908 limit up close, which a curve fits badly. */
    public static int HOOD_FIT_DEGREE = 0;

    /**
     * True = RPM and hood both follow a least-squares quartic (degree 4) through POINTS instead of RPM_FIT_DEGREE /
     * HOOD_FIT_DEGREE. On by default (2026-12-12); switched only from Panels or teleop gamepad 2 Y, so it is on after
     * every robot restart; once switched it stays that way across OpModes (autos included). Past the tuned distances the curve clamps to the
     * end; the hood is still kept inside its travel by Hood.
     */
    public static boolean QUARTIC_FIT = true;
    public static final int QUARTIC_DEGREE = 4;

    /** Flywheel center above the floor, inches (CAD). */
    public static double LAUNCH_HEIGHT_IN = 12.5;
    /** Middle of the up cell's opening, inches (manual figure 9-10). */
    public static double CELL_HEIGHT_IN = 59.5;
    public static final double FLYWHEEL_DIAMETER_IN = 72 / 25.4;
    public static final double GRAVITY_IN_PER_S2 = 386.09;

    /** One tuned shot: where the turret stood, in blue field coordinates aiming at blue cell A, and what worked. */
    public static final class Point {
        public final double x;
        public final double y;
        public final double rpm;
        public final double hood;

        Point(double x, double y, double rpm, double hood) {
            this.x = x;
            this.y = y;
            this.rpm = rpm;
            this.hood = hood;
        }

    }

    static Point point(double x, double y, double rpm, double hood) {
        return new Point(x, y, rpm, hood);
    }


    /**
     * Shot Tuner points, stored as robot spots so the distance table follows the goal: move Field's cell A and every
     * distance is measured again from these spots. Paste Shot Tuner's POINTS line here.
     * Retuned 2026-12-02 (every 5 in, 25-65 in, 9-14 volleys each, 78-97.5% scored). They came as distances; their
     * spots are placed on a line running north-west from cell A (85.75, 90.0) at that distance.
     */
    public static final List<Point> POINTS = Collections.unmodifiableList(Arrays.asList(
            point(68.07, 107.68, 1275, 0.908), // 25 in
            point(64.54, 111.21, 1275, 0.885), // 30 in
            point(61.00, 114.75, 1300, 0.775), // 35 in
            point(57.47, 118.28, 1350, 0.735), // 40 in
            point(53.93, 121.82, 1375, 0.610), // 45 in
            point(50.39, 125.36, 1425, 0.450), // 50 in
            point(46.86, 128.89, 1450, 0.505), // 55 in
            point(43.32, 132.43, 1475, 0.430), // 60 in
            point(39.79, 135.96, 1500, 0.430))); // 65 in

    private static LinearTable rpmTable;
    private static LinearTable hoodTable;
    private static PolyFit rpmFit;
    private static PolyFit hoodFit;
    private static double builtForX = Double.NaN;
    private static double builtForY = Double.NaN;
    private static int builtForRpmDegree = -1;
    private static int builtForHoodDegree = -1;

    public static int rpmDegree() {
        return QUARTIC_FIT ? QUARTIC_DEGREE : RPM_FIT_DEGREE;
    }

    public static int hoodDegree() {
        return QUARTIC_FIT ? QUARTIC_DEGREE : HOOD_FIT_DEGREE;
    }

    /** Distance -> flywheel RPM, from POINTS and where cell A is now. */
    public static LinearTable rpmTable() {
        rebuildIfTheGoalMoved();
        return rpmTable;
    }

    /** Distance -> hood servo position, from POINTS and where cell A is now. */
    public static LinearTable hoodTable() {
        rebuildIfTheGoalMoved();
        return hoodTable;
    }

    private static synchronized void rebuildIfTheGoalMoved() {
        double cellX = Field.cellX(Alliance.BLUE, HiveCell.A);
        double cellY = Field.cellY(Alliance.BLUE, HiveCell.A);
        int rpmDegree = rpmDegree();
        int hoodDegree = hoodDegree();
        if (rpmTable != null && cellX == builtForX && cellY == builtForY
                && rpmDegree == builtForRpmDegree && hoodDegree == builtForHoodDegree) {
            return;
        }
        LinearTable rpm = new LinearTable();
        LinearTable hood = new LinearTable();
        int n = POINTS.size();
        double[] distances = new double[n];
        double[] rpms = new double[n];
        double[] hoods = new double[n];
        for (int i = 0; i < n; i++) {
            Point p = POINTS.get(i);
            double distance = Math.hypot(cellX - p.x, cellY - p.y);
            rpm.put(distance, p.rpm);
            hood.put(distance, p.hood);
            distances[i] = distance;
            rpms[i] = p.rpm;
            hoods[i] = p.hood;
        }
        rpmTable = rpm;
        hoodTable = hood;
        rpmFit = rpmDegree > 0 ? PolyFit.fit(distances, rpms, rpmDegree) : null;
        hoodFit = hoodDegree > 0 ? PolyFit.fit(distances, hoods, hoodDegree) : null;
        builtForX = cellX;
        builtForY = cellY;
        builtForRpmDegree = rpmDegree;
        builtForHoodDegree = hoodDegree;
    }

    /** The least-squares RPM curve in use, or null while RPM interpolates (degree 0 or too few points). */
    public static synchronized PolyFit rpmFit() {
        rebuildIfTheGoalMoved();
        return rpmFit;
    }

    /** As rpmFit(), for the hood. */
    public static synchronized PolyFit hoodFit() {
        rebuildIfTheGoalMoved();
        return hoodFit;
    }

    /**
     * One line per tuned point: its distance, what was tuned, and how far the fit misses it ("fit off" while
     * interpolating). A point that misses by far more than the rest is worth tuning again.
     */
    public static List<String> fitMisses() {
        PolyFit rFit = rpmFit();
        PolyFit hFit = hoodFit();
        double cellX = Field.cellX(Alliance.BLUE, HiveCell.A);
        double cellY = Field.cellY(Alliance.BLUE, HiveCell.A);
        List<String> out = new ArrayList<>();
        for (Point p : POINTS) {
            double d = Math.hypot(cellX - p.x, cellY - p.y);
            String rpm = rFit == null ? "fit off" : String.format(Locale.US, "%+.0f", p.rpm - rFit.get(d));
            String hood = hFit == null ? "fit off" : String.format(Locale.US, "%+.3f", p.hood - hFit.get(d));
            out.add(String.format(Locale.US, "%.1f in: rpm %.0f (miss %s) hood %.3f (miss %s)", d, p.rpm, rpm, p.hood, hood));
        }
        return out;
    }

    /**
     * Distance -> ball flight time (turret to the cell rim), seconds; empty = physics estimate.
     * 2026-12-02, from three 240 fps videos, launch to the ball crossing the cell rim (each ball of a volley is
     * slower: the flywheel drops): 45 in (1375 rpm, hood 0.61) 0.55 and 0.60 s; 55 in (1450, 0.505) 0.42, 0.52 and
     * 0.55 s; 60 in (1475, 0.43) 0.53, 0.49, 0.52 and 0.55 s. Rows: the averages, 45 in 0.58, 55 in 0.50, 60 in 0.52;
     * 50 in between. Far shots are flatter and faster, so they land sooner than the 45 in arc. 25-40 in:
     * physicsFlightTimeS (the slowest arc that reaches the cell, which matched 45 in), not measured. 65 in: 0.52 as
     * at 60 in (same hood), not measured. Past either end the time clamps.
     */
    public static final LinearTable FLIGHT_S = new LinearTable()
            .put(25.0, 0.525)
            .put(30.0, 0.537)
            .put(35.0, 0.551)
            .put(40.0, 0.565)
            .put(45.0, 0.580)
            .put(50.0, 0.540)
            .put(55.0, 0.500)
            .put(60.0, 0.520)
            .put(65.0, 0.520);

    private ShotTable() {
    }

    public static double rpm(double distanceIn) {
        PolyFit fit = rpmFit();
        return (fit != null ? fit.get(distanceIn) : rpmTable().get(distanceIn)) * RPM_SCALE;
    }

    public static double hood(double distanceIn) {
        PolyFit fit = hoodFit();
        return fit != null ? fit.get(distanceIn) : hoodTable().get(distanceIn);
    }

    public static double flightTimeS(double distanceIn) {
        if (!FLIGHT_S.isEmpty()) {
            return FLIGHT_S.get(distanceIn);
        }
        return physicsFlightTimeS(distanceIn);
    }

    /**
     * Flight time of the slowest arc that reaches the cell: the ball rises CELL_HEIGHT_IN - LAUNCH_HEIGHT_IN over
     * distanceIn. That arc takes sqrt(2 * straight-line distance / g). It needs no exit speed or hood angle (neither is
     * measured), and tuned shots sit near it because it is the one least sensitive to RPM. A faster, flatter shot lands
     * a little sooner; LEAD_GAIN takes up the difference.
     */
    static double physicsFlightTimeS(double distanceIn) {
        if (!(distanceIn > 0)) {
            return 0;
        }
        double rise = CELL_HEIGHT_IN - LAUNCH_HEIGHT_IN;
        return Math.sqrt(2 * Math.hypot(distanceIn, rise) / GRAVITY_IN_PER_S2);
    }
}
