package org.firstinspires.ftc.teamcode.vision;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.field.Field;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * A planned floor-pickup curve: P0 = the robot, P1..Pn = aim points in order (see BallPicker). Between each pair a
 * cubic Bezier with control points Pi + Ti * h * L and P(i+1) - T(i+1) * h * L (Ti unit tangents, L the chord, h the
 * handle). The run ends where the planner says: part-way along the last aim's Bezier (cut, the u where it stops), or
 * a short straight extension past Pn along its tangent. Plain geometry, no Pedro: the planner and the drawing use it,
 * FloorCommands turns it into a Pedro path. Immutable.
 */
public final class BallCurve {

    /** No balls: nothing to drive. */
    public static final BallCurve EMPTY = new BallCurve(new double[0], new double[0], new double[0], new double[0],
            0, 1, 0, false, 0, Double.POSITIVE_INFINITY, Collections.<FloorBall>emptyList());

    /** P0..Pn, then the extension end if there is one. */
    private final double[] px;
    private final double[] py;
    private final double[] tx;
    private final double[] ty;
    private final int aimCount;
    /** The last aim's Bezier is driven only to this u (1 = all of it). */
    private final double cut;
    private final double handle;
    private final boolean startTurn;
    private final double robotHeading;
    private final double cost;
    private final List<FloorBall> covered;
    private final List<FloorBall> grabbed;
    /** Inches the robot drives straight backward (at robotHeading) before any start turn; 0 = none. */
    private final double backup;
    private List<Pose> aims;
    private List<Pose> samples;

    /**
     * Points P0..Pn (plus the extension end, tangent = Tn, if the run goes past Pn) and their unit tangents.
     * aimCount = n. cut: the u on the last aim's Bezier where the run stops (1 = at Pn or beyond). startTurn: the
     * robot turns in place at P0 from robotHeading to the tangent at P0 first. cost: the planner's score, +inf if
     * unsafe or unscored. covered: the balls the curve sweeps into the intake.
     */
    BallCurve(double[] px, double[] py, double[] tx, double[] ty, int aimCount, double cut, double handle,
              boolean startTurn, double robotHeading, double cost, List<FloorBall> covered) {
        this(px, py, tx, ty, aimCount, cut, handle, startTurn, robotHeading, cost, covered,
                Collections.<FloorBall>emptyList());
    }

    /** As above; grabbed: the covered balls taken only by a grab zone (see grabbed()). */
    BallCurve(double[] px, double[] py, double[] tx, double[] ty, int aimCount, double cut, double handle,
              boolean startTurn, double robotHeading, double cost, List<FloorBall> covered, List<FloorBall> grabbed) {
        this(px, py, tx, ty, aimCount, cut, handle, startTurn, robotHeading, cost, covered, grabbed, 0);
    }

    /**
     * As above; backup: the robot first drives this far straight backward (heading robotHeading) to P0, then the
     * start turn if any, then the curve (Fix 10). cost must already include the back-up.
     */
    BallCurve(double[] px, double[] py, double[] tx, double[] ty, int aimCount, double cut, double handle,
              boolean startTurn, double robotHeading, double cost, List<FloorBall> covered, List<FloorBall> grabbed,
              double backup) {
        this.backup = Math.max(0, backup);
        this.grabbed = Collections.unmodifiableList(new ArrayList<>(grabbed));
        this.px = px;
        this.py = py;
        this.tx = tx;
        this.ty = ty;
        this.aimCount = aimCount;
        this.cut = cut;
        this.handle = handle;
        this.startTurn = startTurn;
        this.robotHeading = robotHeading;
        this.cost = cost;
        this.covered = Collections.unmodifiableList(new ArrayList<>(covered));
    }

    public boolean isEmpty() {
        return aimCount == 0;
    }

    /** The balls this curve sweeps into the intake (empty if unchecked). */
    public List<FloorBall> covered() {
        return covered;
    }

    /**
     * The covered balls taken only by the GRAB ZONE (BallPicker.inGrabZone): in front of the bumper, inside the
     * opening, where the robot stops at the end or turns in place at the start with the intake running. They count
     * as taken (the hopper must hold them) but rely on the rollers' reach, so the planner prefers plans without them.
     */
    public List<FloorBall> grabbed() {
        return grabbed;
    }

    /** Aim points on the curve. */
    public int aimCount() {
        return aimCount;
    }

    /** Bezier segments: one per aim, plus the straight extension if the run goes past the last aim. */
    public int segmentCount() {
        return isEmpty() ? 0 : px.length - 1;
    }

    /** True if the robot first turns in place at P0 to face along the curve. */
    public boolean startTurn() {
        return startTurn;
    }

    /** The robot's heading before any start turn. */
    public double robotHeading() {
        return robotHeading;
    }

    /** The planner's score (inches of curve + TURN_COST_IN_PER_RAD per radian turned); +inf if unscored. */
    public double cost() {
        return cost;
    }

    /** Inches of straight back-up before the start turn and the curve (0 = none). */
    public double backup() {
        return backup;
    }

    /**
     * Where the stage really begins: before the back-up, backup() inches ahead of P0 along robotHeading, facing
     * robotHeading (= P0 itself, at robotHeading, with no back-up).
     */
    public Pose backupStart() {
        return new Pose(px[0] + Math.cos(robotHeading) * backup, py[0] + Math.sin(robotHeading) * backup,
                robotHeading);
    }

    /** P0 at robotHeading: where the back-up ends, before any start turn. */
    public Pose backupEnd() {
        return new Pose(px[0], py[0], robotHeading);
    }

    /**
     * Poses along the back-up from backupStart() to backupEnd(), at most BallPicker.SAMPLE_IN apart, heading =
     * robotHeading (the robot faces forward while it backs); empty with no back-up. Not part of samples().
     */
    public List<Pose> backupSamples() {
        List<Pose> out = new ArrayList<>();
        if (isEmpty() || backup <= 0) {
            return out;
        }
        int steps = Math.max(1, (int) Math.ceil(backup / BallPicker.SAMPLE_IN));
        double cos = Math.cos(robotHeading);
        double sin = Math.sin(robotHeading);
        for (int s = 0; s <= steps; s++) {
            double left = backup * (1 - (double) s / steps);
            out.add(new Pose(px[0] + cos * left, py[0] + sin * left, robotHeading));
        }
        return out;
    }

    /** This curve with a back-up of `in` inches before it (P0 = where the back-up ends) and extraCost on its score. */
    BallCurve withBackup(double in, double extraCost) {
        if (isEmpty()) {
            return this;
        }
        return new BallCurve(px, py, tx, ty, aimCount, cut, handle, startTurn, robotHeading, cost + extraCost, covered,
                grabbed, in);
    }

    /** P0 with the tangent heading there (the heading the drive starts at, after any start turn). */
    public Pose start() {
        return pose(0);
    }

    /** Where the run ends, with the tangent heading there. */
    public Pose end() {
        int seg = segmentCount() - 1;
        double[] p = point(seg, 1);
        return new Pose(p[0], p[1], heading(seg, 1));
    }

    /** The aim points P1..Pn in order, with the tangent heading there. */
    public List<Pose> aims() {
        if (aims == null) {
            List<Pose> out = new ArrayList<>();
            for (int i = 1; i <= aimCount; i++) {
                out.add(pose(i));
            }
            aims = Collections.unmodifiableList(out);
        }
        return aims;
    }

    private Pose pose(int i) {
        return new Pose(px[i], py[i], Math.atan2(ty[i], tx[i]));
    }

    /** Segment seg's control points as x0, y0, x1, y1, x2, y2, x3, y3 (the last aim's cut to where the run stops). */
    public double[] controls(int seg) {
        double[] c = fullControls(seg);
        return seg == aimCount - 1 && cut < 1 ? split(c, cut) : c;
    }

    private double[] fullControls(int seg) {
        double l = Math.hypot(px[seg + 1] - px[seg], py[seg + 1] - py[seg]);
        double a = handle * l;
        return new double[] {
                px[seg], py[seg],
                px[seg] + tx[seg] * a, py[seg] + ty[seg] * a,
                px[seg + 1] - tx[seg + 1] * a, py[seg + 1] - ty[seg + 1] * a,
                px[seg + 1], py[seg + 1]};
    }

    /** The first part, u in [0, at], of a cubic Bezier, as its own cubic (de Casteljau). */
    static double[] split(double[] c, double at) {
        double[] out = new double[8];
        for (int k = 0; k < 2; k++) {
            double p0 = c[k];
            double p1 = c[2 + k];
            double p2 = c[4 + k];
            double p3 = c[6 + k];
            double a = p0 + (p1 - p0) * at;
            double b = p1 + (p2 - p1) * at;
            double cc = p2 + (p3 - p2) * at;
            double d = a + (b - a) * at;
            double e = b + (cc - b) * at;
            out[k] = p0;
            out[2 + k] = a;
            out[4 + k] = d;
            out[6 + k] = d + (e - d) * at;
        }
        return out;
    }

    /** The point on segment seg at u in [0, 1], as {x, y}. */
    public double[] point(int seg, double u) {
        double[] c = controls(seg);
        double[] out = new double[2];
        bezier(c, u, out);
        return out;
    }

    /** The tangent heading on segment seg at u in [0, 1] (NaN where the curve has no direction). */
    public double heading(int seg, double u) {
        double[] c = controls(seg);
        double[] d = new double[2];
        derivative(c, u, d);
        if (Math.hypot(d[0], d[1]) < 1e-12) {
            return Double.NaN;
        }
        return Math.atan2(d[1], d[0]);
    }

    /** Unsigned curvature (1/in) on segment seg at u in [0, 1]; +inf where the curve has no direction. */
    public double curvature(int seg, double u) {
        double[] c = controls(seg);
        double[] d = new double[2];
        double[] dd = new double[2];
        derivative(c, u, d);
        second(c, u, dd);
        return curvature(d, dd);
    }

    /** |B' x B''| / |B'|^3, +inf for |B'| ~ 0. */
    static double curvature(double[] d, double[] dd) {
        double speed = Math.hypot(d[0], d[1]);
        if (speed < 1e-9) {
            return Double.POSITIVE_INFINITY;
        }
        return Math.abs(d[0] * dd[1] - d[1] * dd[0]) / (speed * speed * speed);
    }

    /**
     * Points along the whole run, at most BallPicker.SAMPLE_IN apart, heading = the tangent. The SAME points the
     * planner judged (Fix 10 follow-up: BallPicker.rest() walks these, so the safety check sees only what the planner
     * saw): each Bezier at u = s / steps(its full controls); the last aim's Bezier only while u is short of the cut,
     * then the cut point; the straight extension every SAMPLE_IN from the last aim, then its end.
     */
    public List<Pose> samples() {
        if (samples == null) {
            List<Pose> out = new ArrayList<>();
            double[] p = new double[2];
            double[] d = new double[2];
            for (int seg = 0; seg < segmentCount(); seg++) {
                if (seg == aimCount) {
                    // The straight extension past the last aim.
                    double ext = Math.hypot(px[seg + 1] - px[seg], py[seg + 1] - py[seg]);
                    double h = Math.atan2(ty[seg], tx[seg]);
                    for (int k = 1; ; k++) {
                        double e = Math.min(k * BallPicker.SAMPLE_IN, ext);
                        out.add(new Pose(px[seg] + tx[seg] * e, py[seg] + ty[seg] * e, h));
                        if (e >= ext) {
                            break;
                        }
                    }
                    continue;
                }
                double[] c = fullControls(seg);
                int steps = steps(c, BallPicker.SAMPLE_IN);
                boolean cutHere = seg == aimCount - 1 && cut < 1;
                for (int s = seg == 0 ? 0 : 1; s <= steps; s++) {
                    double u = (double) s / steps;
                    if (cutHere && u >= cut) {
                        break;
                    }
                    bezier(c, u, p);
                    derivative(c, u, d);
                    out.add(new Pose(p[0], p[1], Math.atan2(d[1], d[0])));
                }
                if (cutHere) {
                    bezier(c, cut, p);
                    derivative(c, cut, d);
                    out.add(new Pose(p[0], p[1], Math.atan2(d[1], d[0])));
                }
            }
            samples = Collections.unmodifiableList(out);
        }
        return samples;
    }

    /** The same curve rotated 180 deg about the field centre (blue plan to red). */
    BallCurve rotate180() {
        if (isEmpty()) {
            return this;
        }
        int n = px.length;
        double[] rx = new double[n];
        double[] ry = new double[n];
        double[] rtx = new double[n];
        double[] rty = new double[n];
        for (int i = 0; i < n; i++) {
            rx[i] = Field.SIZE_IN - px[i];
            ry[i] = Field.SIZE_IN - py[i];
            rtx[i] = -tx[i];
            rty[i] = -ty[i];
        }
        List<FloorBall> rc = new ArrayList<>();
        for (FloorBall b : covered) {
            rc.add(new FloorBall(Field.SIZE_IN - b.x, Field.SIZE_IN - b.y));
        }
        List<FloorBall> rg = new ArrayList<>();
        for (FloorBall b : grabbed) {
            rg.add(new FloorBall(Field.SIZE_IN - b.x, Field.SIZE_IN - b.y));
        }
        return new BallCurve(rx, ry, rtx, rty, aimCount, cut, handle, startTurn, robotHeading + Math.PI, cost, rc,
                rg, backup);
    }

    /** Uniform-u steps that keep samples at most stepIn apart: |B'| <= 3 * the longest control-polygon edge. */
    static int steps(double[] c, double stepIn) {
        double edge = 0;
        for (int i = 0; i < 6; i += 2) {
            edge = Math.max(edge, Math.hypot(c[i + 2] - c[i], c[i + 3] - c[i + 1]));
        }
        return Math.max(1, (int) Math.ceil(3 * edge / stepIn));
    }

    /** Cubic Bezier point at u into out. */
    static void bezier(double[] c, double u, double[] out) {
        double v = 1 - u;
        double b0 = v * v * v;
        double b1 = 3 * v * v * u;
        double b2 = 3 * v * u * u;
        double b3 = u * u * u;
        out[0] = b0 * c[0] + b1 * c[2] + b2 * c[4] + b3 * c[6];
        out[1] = b0 * c[1] + b1 * c[3] + b2 * c[5] + b3 * c[7];
    }

    /** Cubic Bezier second derivative at u into out. */
    static void second(double[] c, double u, double[] out) {
        double a = 6 * (1 - u);
        double b = 6 * u;
        out[0] = a * (c[4] - 2 * c[2] + c[0]) + b * (c[6] - 2 * c[4] + c[2]);
        out[1] = a * (c[5] - 2 * c[3] + c[1]) + b * (c[7] - 2 * c[5] + c[3]);
    }

    /** Cubic Bezier derivative at u into out. */
    static void derivative(double[] c, double u, double[] out) {
        double v = 1 - u;
        double a = 3 * v * v;
        double b = 6 * v * u;
        double d = 3 * u * u;
        out[0] = a * (c[2] - c[0]) + b * (c[4] - c[2]) + d * (c[6] - c[4]);
        out[1] = a * (c[3] - c[1]) + b * (c[5] - c[3]) + d * (c[7] - c[5]);
    }
}
