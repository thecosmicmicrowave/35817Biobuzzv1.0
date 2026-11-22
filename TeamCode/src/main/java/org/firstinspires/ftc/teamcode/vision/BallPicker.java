package org.firstinspires.ftc.teamcode.vision;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Field;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;

/**
 * Which floor balls to take and the one smooth curve that takes them (see {@link BallCurve}).
 * <p>
 * The curve runs through a few AIM points (ball centres, points on the robot's heading line level with a ball, or the
 * midpoint of two balls side by side) without stopping,
 * intake leading (heading = the curve tangent), then RUN_PAST_IN beyond the last aim. A ball is taken when the curve
 * sweeps it into the intake: at some sample its centre is between the robot centre and the front bumper and wholly
 * inside the INTAKE_WIDTH_IN opening ({@link #coverage}). So one aim can take a whole column of balls.
 * <p>
 * Tangents: at the robot, its heading, unless the first aim is more than START_TURN_DEG off it (then it turns in place
 * first); at each aim, the direction from the point before to the point after; at the last aim, the direction from the
 * point before (so the run-past is straight on). Cubic Beziers with handles HANDLE * the chord, so joints are smooth.
 * <p>
 * Search: every sequence of up to maxBalls aims. Best = most balls taken (never more than maxBalls: sweeping more is
 * not allowed), then the lowest score = curve length + TURN_COST_IN_PER_RAD * every radian the heading turns. A chain
 * is out if any sample puts the robot centre over the centre line, the footprint within WALL_MARGIN_IN of a wall or on
 * the hive frame, bends tighter than MIN_RADIUS_IN, or the start turn sweeps through a wall or the frame; or if any
 * seen ball enters the footprint before it is in the intake (a bumper would push it), or a ball on the other half
 * enters the intake. Red plans as blue rotated 180 deg about the field centre.
 */
@Configurable
public final class BallPicker {

    /** Balls closer than this are one ball. */
    public static double MERGE_IN = 3;
    /** A ball must be this far inside our half. */
    public static double HALF_MARGIN_IN = 2;
    /** The footprint stays this far inside the walls (bumper clearance). */
    public static double WALL_MARGIN_IN = 1.0;
    /** Most balls one pickup takes. */
    public static int MAX_BALLS = 4;
    /** Drive on this far past the last aim point, so the intake has swallowed it. */
    public static double RUN_PAST_IN = 6;
    /** First aim further than this off the robot's heading: turn in place to face it before driving. */
    public static double START_TURN_DEG = 45;
    /** Bezier handle length as a fraction of the chord between two points. */
    public static double HANDLE = 0.35;
    /** Score: inches of curve one radian of heading change is worth. */
    public static double TURN_COST_IN_PER_RAD = 12;
    /** Tightest turn radius allowed anywhere on the curve: the real heading lags in tighter bends. */
    public static double MIN_RADIUS_IN = 8;
    /** Intake opening width. A ball is taken when it passes the front bumper wholly inside the opening. */
    public static double INTAKE_WIDTH_IN = 12.75;
    /** Let a ball overhang the opening edge by this much and still count as taken (0 = the whole ball inside). */
    public static double EDGE_GRAB_IN = 0;

    /** coverage(): the ball is clear of the robot. */
    public static final int CLEAR = 0;
    /** coverage(): the ball is in the intake (front bumper passed over it, wholly inside the opening). */
    public static final int COVERED = 1;
    /** coverage(): the ball centre is inside the footprint but not in the intake (a bumper would push it). */
    public static final int HIT = 2;

    /** Tests only: false turns off the lower-bound pruning (same answer, every sequence walked). */
    static boolean boundPruning = true;

    /** Safety samples are at most this far apart along the curve. */
    public static final double SAMPLE_IN = 1;
    /** Ball-centre aims: the nearest this many that a one-aim curve can reach. */
    static final int MAX_CANDIDATES = 8;
    /** All aims (centres first, then heading-line aims, then side-by-side midpoints). */
    static final int MAX_AIMS = 10;
    /** Balls checked for coverage and bumps (a bit each in a long). */
    private static final int MAX_TRACKED = 63;
    private static final int TURN_SAMPLES = 12;
    private static final double TINY = 1e-6;
    /** Scores this close are equal (sampling noise); the chain with fewer aims wins. */
    private static final double TIE_IN = 1e-3;
    /** Robot centre to its farthest footprint corner (front corners), plus a hair for rounding. */
    private static final double REACH = Math.hypot(Math.max(Field.ROBOT_FRONT_IN, Field.ROBOT_BACK_IN),
            Field.ROBOT_SIDE_IN) + 1e-9;

    private BallPicker() {
    }

    /** Balls within MERGE_IN of a group's average join it; the result is the group averages, first-seen order. */
    public static List<FloorBall> merge(List<FloorBall> balls) {
        List<double[]> groups = new ArrayList<>();
        for (FloorBall ball : balls) {
            double[] home = null;
            for (double[] g : groups) {
                if (Math.hypot(g[0] / g[2] - ball.x, g[1] / g[2] - ball.y) < MERGE_IN) {
                    home = g;
                    break;
                }
            }
            if (home == null) {
                groups.add(new double[] {ball.x, ball.y, 1});
            } else {
                home[0] += ball.x;
                home[1] += ball.y;
                home[2] += 1;
            }
        }
        List<FloorBall> merged = new ArrayList<>();
        for (double[] g : groups) {
            merged.add(new FloorBall(g[0] / g[2], g[1] / g[2]));
        }
        return merged;
    }

    /** The ball is HALF_MARGIN_IN or more inside our half. */
    public static boolean ballOnOurHalf(Alliance alliance, double x) {
        double mid = Field.SIZE_IN / 2;
        return alliance == Alliance.BLUE ? x >= mid + HALF_MARGIN_IN : x <= mid - HALF_MARGIN_IN;
    }

    /** Half the opening a ball centre may be off the robot's centre line and still be wholly inside it. */
    public static double openingHalfWidth() {
        return INTAKE_WIDTH_IN / 2 - BallGeometry.BALL_RADIUS_IN + EDGE_GRAB_IN;
    }

    /**
     * Where a ball (bx, by) is relative to the robot at (x, y) facing the unit vector (tx, ty): COVERED if its centre
     * is between the robot centre and the front bumper (0..ROBOT_FRONT_IN ahead) and within openingHalfWidth() of
     * the centre line; HIT if its centre is elsewhere inside the footprint; else CLEAR.
     */
    public static int coverage(double x, double y, double tx, double ty, double bx, double by) {
        double dx = bx - x;
        double dy = by - y;
        double forward = dx * tx + dy * ty;
        if (forward > Field.ROBOT_FRONT_IN || forward < -Field.ROBOT_BACK_IN) {
            return CLEAR;
        }
        double left = Math.abs(dy * tx - dx * ty);
        if (left > Field.ROBOT_SIDE_IN) {
            return CLEAR;
        }
        return forward >= 0 && left <= openingHalfWidth() ? COVERED : HIT;
    }

    /**
     * A turn in place at (x, y) from heading `from` to `to` (radians, the short way) keeps the footprint inside the
     * walls with WALL_MARGIN_IN and off the hive frame at every one of TURN_SAMPLES + 1 headings (the same rule as the
     * planner's start-turn sweep). Alliance-free: the walls and frame are symmetric.
     */
    public static boolean turnClear(double x, double y, double from, double to) {
        double sweep = wrap(to - from);
        for (int s = 0; s <= TURN_SAMPLES; s++) {
            if (!footprintFits(x, y, from + sweep * s / TURN_SAMPLES)) {
                return false;
            }
        }
        return true;
    }

    /** The best curve (most balls taken, then lowest score), or BallCurve.EMPTY. */
    public static BallCurve route(Pose robot, List<FloorBall> seen, Alliance alliance, int maxBalls) {
        if (alliance == Alliance.RED) {
            // Plans red as blue rotated 180 deg. Exact only while the walls and the hive frame are symmetric about the
            // field centre: the @Configurable Field.FRAME_* must stay centred (MIN + MAX = SIZE_IN on each axis), or
            // red would be checked against a frame mirrored to the wrong place.
            return routeBlue(Field.rotate180(robot), rotate(seen), maxBalls).rotate180();
        }
        return routeBlue(robot, seen, maxBalls);
    }

    /** The curve through these aim points in this order, no checks, nothing covered (EMPTY for none). */
    public static BallCurve curve(Pose robot, List<FloorBall> aims) {
        return build(robot, aims, Double.POSITIVE_INFINITY, Collections.<FloorBall>emptyList());
    }

    /** This aim sequence's score ignoring balls (walls, frame, centre line, radius, start turn), +inf if unsafe. */
    static double cost(Pose robot, List<FloorBall> aims, Alliance alliance) {
        if (aims.isEmpty()) {
            return Double.POSITIVE_INFINITY;
        }
        if (alliance == Alliance.RED) {
            return cost(Field.rotate180(robot), rotate(aims), Alliance.BLUE);
        }
        return new Planner(robot, aims, Collections.<FloorBall>emptyList(), Integer.MAX_VALUE)
                .evaluate(identity(aims.size()));
    }

    /**
     * This aim sequence judged against these seen balls: the curve with what it covers, cost = its score, or +inf if
     * it is unsafe, bumps a ball, or takes more than maxBalls.
     */
    static BallCurve check(Pose robot, List<FloorBall> aims, List<FloorBall> seen, Alliance alliance, int maxBalls) {
        if (alliance == Alliance.RED) {
            return check(Field.rotate180(robot), rotate(aims), rotate(seen), Alliance.BLUE, maxBalls).rotate180();
        }
        if (aims.isEmpty()) {
            return BallCurve.EMPTY;
        }
        Planner planner = new Planner(robot, aims, tracked(robot, seen), maxBalls);
        double score = planner.evaluate(identity(aims.size()));
        return build(robot, aims, score, planner.balls(planner.lastCover));
    }

    private static int[] identity(int n) {
        int[] order = new int[n];
        for (int i = 0; i < n; i++) {
            order[i] = i + 1;
        }
        return order;
    }

    private static List<FloorBall> rotate(List<FloorBall> balls) {
        List<FloorBall> out = new ArrayList<>();
        for (FloorBall b : balls) {
            out.add(new FloorBall(Field.SIZE_IN - b.x, Field.SIZE_IN - b.y));
        }
        return out;
    }

    private static BallCurve routeBlue(Pose robot, List<FloorBall> seen, int maxBalls) {
        int most = Math.min(maxBalls, MAX_BALLS);
        if (most <= 0) {
            return BallCurve.EMPTY;
        }
        List<FloorBall> aims = aims(robot, seen);
        if (aims.isEmpty()) {
            return BallCurve.EMPTY;
        }
        Planner planner = new Planner(robot, aims, tracked(robot, seen), most);
        int[] best = planner.search();
        if (best == null) {
            return BallCurve.EMPTY;
        }
        List<FloorBall> ordered = new ArrayList<>();
        for (int i : best) {
            ordered.add(aims.get(i - 1));
        }
        return build(robot, ordered, planner.bestScore, planner.balls(planner.bestCover));
    }

    /** The merged balls, nearest MAX_TRACKED: every ball the plan must take or keep clear of. */
    private static List<FloorBall> tracked(Pose robot, List<FloorBall> seen) {
        List<FloorBall> all = merge(seen);
        sortByDistance(robot, all);
        return all.size() > MAX_TRACKED ? new ArrayList<>(all.subList(0, MAX_TRACKED)) : all;
    }

    private static void sortByDistance(Pose robot, List<FloorBall> balls) {
        final double rx = robot.x();
        final double ry = robot.y();
        Collections.sort(balls, new Comparator<FloorBall>() {
            @Override
            public int compare(FloorBall a, FloorBall b) {
                return Double.compare(Math.hypot(a.x - rx, a.y - ry), Math.hypot(b.x - rx, b.y - ry));
            }
        });
    }

    /** A one-aim curve to this point is safe (walls, frame, centre line, radius, start turn; balls ignored). */
    private static boolean reachable(Pose robot, FloorBall aim) {
        return new Planner(robot, Collections.singletonList(aim), Collections.<FloorBall>emptyList(),
                Integer.MAX_VALUE).evaluate(new int[] {1}) < Double.POSITIVE_INFINITY;
    }

    /**
     * Blue: merged balls on our half that a one-aim curve can reach, nearest MAX_CANDIDATES. Filtered before the cut
     * so balls that can never be aimed at (in a corner, by the frame) do not crowd out ones that can.
     */
    static List<FloorBall> candidates(Pose robot, List<FloorBall> seen) {
        List<FloorBall> kept = new ArrayList<>();
        for (FloorBall ball : merge(seen)) {
            if (ballOnOurHalf(Alliance.BLUE, ball.x) && reachable(robot, ball)) {
                kept.add(ball);
            }
        }
        sortByDistance(robot, kept);
        return kept.size() > MAX_CANDIDATES ? new ArrayList<>(kept.subList(0, MAX_CANDIDATES)) : kept;
    }

    /**
     * Blue aim points, to MAX_AIMS, each reachable by a one-aim curve: the candidate ball centres; then points on the
     * robot's heading line level with each ball within the opening of it; then midpoints of two balls on our half
     * close enough side by side that one pass through the midpoint can take both. Nearest first within each kind.
     */
    static List<FloorBall> aims(Pose robot, List<FloorBall> seen) {
        List<FloorBall> aims = candidates(robot, seen);
        List<FloorBall> wanted = new ArrayList<>();
        for (FloorBall b : merge(seen)) {
            if (ballOnOurHalf(Alliance.BLUE, b.x)) {
                wanted.add(b);
            }
        }
        sortByDistance(robot, wanted);
        if (wanted.size() > MAX_TRACKED) {
            wanted = new ArrayList<>(wanted.subList(0, MAX_TRACKED));
        }
        List<FloorBall> mids = new ArrayList<>();
        double span = 2 * openingHalfWidth();
        for (int i = 0; i < wanted.size(); i++) {
            for (int j = i + 1; j < wanted.size(); j++) {
                FloorBall a = wanted.get(i);
                FloorBall b = wanted.get(j);
                if (Math.hypot(a.x - b.x, a.y - b.y) <= span) {
                    mids.add(new FloorBall((a.x + b.x) / 2, (a.y + b.y) / 2));
                }
            }
        }
        // Heading-line aims: a ball the intake can take driving dead straight ahead gets an aim on the robot's heading
        // line level with it. The curve to such an aim is exactly straight (both tangents = the heading), so one pass
        // takes a column up to the full opening either side. One per such ball, so the pass can also stop early.
        double hx = Math.cos(robot.heading());
        double hy = Math.sin(robot.heading());
        List<FloorBall> ahead = new ArrayList<>();
        for (FloorBall b : wanted) {
            double forward = (b.x - robot.x()) * hx + (b.y - robot.y()) * hy;
            double lateral = -(b.x - robot.x()) * hy + (b.y - robot.y()) * hx;
            if (forward > TINY && Math.abs(lateral) <= openingHalfWidth() && Math.abs(lateral) > TINY) {
                ahead.add(new FloorBall(robot.x() + forward * hx, robot.y() + forward * hy));
            }
        }
        sortByDistance(robot, ahead);
        for (FloorBall aim : ahead) {
            if (aims.size() >= MAX_AIMS) {
                break;
            }
            if (reachable(robot, aim)) {
                aims.add(aim);
            }
        }
        sortByDistance(robot, mids);
        for (FloorBall mid : mids) {
            if (aims.size() >= MAX_AIMS) {
                break;
            }
            if (reachable(robot, mid)) {
                aims.add(mid);
            }
        }
        return aims;
    }

    /** The robot turns in place first: the first aim (dx, dy away) is more than START_TURN_DEG off heading. */
    private static boolean needsStartTurn(double heading, double dx, double dy) {
        return Math.abs(wrap(Math.atan2(dy, dx) - heading)) > Math.toRadians(START_TURN_DEG);
    }

    /** Points and tangents for this aim order (the rules in the class comment), as a BallCurve. */
    private static BallCurve build(Pose robot, List<FloorBall> ordered, double cost, List<FloorBall> covered) {
        int n = ordered.size();
        if (n == 0) {
            return BallCurve.EMPTY;
        }
        double[] px = new double[n + 2];
        double[] py = new double[n + 2];
        double[] tx = new double[n + 2];
        double[] ty = new double[n + 2];
        px[0] = robot.x();
        py[0] = robot.y();
        for (int i = 0; i < n; i++) {
            px[i + 1] = ordered.get(i).x;
            py[i + 1] = ordered.get(i).y;
        }
        double h = robot.heading();
        boolean turn = needsStartTurn(h, px[1] - px[0], py[1] - py[0]);
        double[] t = turn ? unit(px[1] - px[0], py[1] - py[0]) : new double[] {Math.cos(h), Math.sin(h)};
        tx[0] = t[0];
        ty[0] = t[1];
        for (int i = 1; i < n; i++) {
            t = unit(px[i + 1] - px[i - 1], py[i + 1] - py[i - 1]);
            tx[i] = t[0];
            ty[i] = t[1];
        }
        t = unit(px[n] - px[n - 1], py[n] - py[n - 1]);
        tx[n] = t[0];
        ty[n] = t[1];
        px[n + 1] = px[n] + tx[n] * RUN_PAST_IN;
        py[n + 1] = py[n] + ty[n] * RUN_PAST_IN;
        tx[n + 1] = tx[n];
        ty[n + 1] = ty[n];
        return new BallCurve(px, py, tx, ty, HANDLE, turn, h, cost, covered);
    }

    /** Unit vector along (dx, dy); NaNs if it has no length. */
    private static double[] unit(double dx, double dy) {
        double len = Math.hypot(dx, dy);
        if (len < TINY) {
            return new double[] {Double.NaN, Double.NaN};
        }
        return new double[] {dx / len, dy / len};
    }

    private static double wrap(double a) {
        return Math.atan2(Math.sin(a), Math.cos(a));
    }

    /** Blue: the robot centre on our half, the footprint inside the walls (with margin) and off the hive frame. */
    private static boolean fits(double x, double y, double heading) {
        if (Double.isNaN(x) || Double.isNaN(y) || Double.isNaN(heading)) {
            return false;
        }
        if (x < Field.SIZE_IN / 2) {
            return false;
        }
        // Fast path (most samples on open floor): every footprint corner is within REACH of the centre, so a centre
        // that far from the walls and the frame fits at any heading. Otherwise check the corners.
        double lo = WALL_MARGIN_IN + REACH;
        double hi = Field.SIZE_IN - WALL_MARGIN_IN - REACH;
        if (x >= lo && x <= hi && y >= lo && y <= hi
                && (x - REACH > Field.FRAME_MAX_X || x + REACH < Field.FRAME_MIN_X
                || y - REACH > Field.FRAME_MAX_Y || y + REACH < Field.FRAME_MIN_Y)) {
            return true;
        }
        return footprintFits(x, y, heading);
    }

    /**
     * Field.insideWalls(x, y, heading, WALL_MARGIN_IN) && Field.clearOfFrame(x, y, heading, 0), without their
     * double[8] per call (this runs thousands of times a plan on the hub). Same corner arithmetic, same comparisons;
     * BallPickerTest checks they agree.
     */
    static boolean footprintFits(double x, double y, double heading) {
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);
        double lo = WALL_MARGIN_IN;
        double hi = Field.SIZE_IN - WALL_MARGIN_IN;
        double minX = Double.MAX_VALUE;
        double maxX = -Double.MAX_VALUE;
        double minY = Double.MAX_VALUE;
        double maxY = -Double.MAX_VALUE;
        for (int i = 0; i < 4; i++) {
            // Front-left, front-right, back-right, back-left, as Field.footprintCorners.
            double forward = i < 2 ? Field.ROBOT_FRONT_IN : -Field.ROBOT_BACK_IN;
            double left = i == 0 || i == 3 ? Field.ROBOT_SIDE_IN : -Field.ROBOT_SIDE_IN;
            double cx = x + forward * cos - left * sin;
            double cy = y + forward * sin + left * cos;
            if (cx < lo || cx > hi || cy < lo || cy > hi) {
                return false;
            }
            minX = Math.min(minX, cx);
            maxX = Math.max(maxX, cx);
            minY = Math.min(minY, cy);
            maxY = Math.max(maxY, cy);
        }
        return maxX < Field.FRAME_MIN_X || minX > Field.FRAME_MAX_X
                || maxY < Field.FRAME_MIN_Y || minY > Field.FRAME_MAX_Y;
    }

    /**
     * Scores aim sequences, blue only. Point 0 is the robot, 1..m the aims. Each piece of a chain (the start turn,
     * each Bezier, the run past) depends only on its ends and their neighbours, so each is memoised with its score
     * (+inf if unsafe), the wanted balls it sweeps into the intake (cover) and the balls it pushes before taking them
     * (hit). A chain is valid if no piece hits a ball that an earlier piece has not already taken.
     */
    private static final class Planner {
        final double[] px;
        final double[] py;
        final double heading;
        final int m;
        /** Index meaning "no point before" (the robot) or "no point after" (the last aim). */
        final int none;
        final int maxBalls;
        final List<FloorBall> tracked;
        final double[] bx;
        final double[] by;
        final long wanted;
        /** The wanted balls at each aim (one for a centre, two for a midpoint). */
        final long[] aimBalls;
        final double[] segMemo;
        final long[] segCover;
        final long[] segHit;
        final double[] runMemo;
        final long[] runCover;
        final long[] runHit;
        final double[] startMemo;
        final long[] startCover;
        final long[] startHit;
        final double[] controls = new double[8];
        final double[] p = new double[2];
        final double[] d = new double[2];
        final double[] dd = new double[2];
        final int[] near;
        /** Set by sample() and sweep(). */
        long pieceCover;
        long pieceHit;
        /** Set by evaluate(). */
        long lastCover;

        int[] order;
        boolean[] used;
        int[] bestOrder;
        double bestScore;
        int bestCount;
        long bestCover;
        int potential;

        Planner(Pose robot, List<FloorBall> aims, List<FloorBall> tracked, int maxBalls) {
            m = aims.size();
            px = new double[m + 1];
            py = new double[m + 1];
            px[0] = robot.x();
            py[0] = robot.y();
            for (int i = 0; i < m; i++) {
                px[i + 1] = aims.get(i).x;
                py[i + 1] = aims.get(i).y;
            }
            heading = robot.heading();
            none = m + 1;
            this.maxBalls = maxBalls;
            this.tracked = tracked;
            int n = tracked.size();
            bx = new double[n];
            by = new double[n];
            long w = 0;
            for (int j = 0; j < n; j++) {
                bx[j] = tracked.get(j).x;
                by[j] = tracked.get(j).y;
                if (ballOnOurHalf(Alliance.BLUE, bx[j])) {
                    w |= 1L << j;
                }
            }
            wanted = w;
            near = new int[n];
            aimBalls = new long[m + 1];
            double half = openingHalfWidth();
            for (int i = 1; i <= m; i++) {
                for (int j = 0; j < n; j++) {
                    // A centre aim is its ball; a midpoint aim is the two balls half a span either side.
                    if ((wanted >> j & 1) != 0 && Math.hypot(bx[j] - px[i], by[j] - py[i]) <= half + TINY) {
                        aimBalls[i] |= 1L << j;
                    }
                }
            }
            int k = m + 2;
            segMemo = new double[k * k * k * k];
            segCover = new long[k * k * k * k];
            segHit = new long[k * k * k * k];
            runMemo = new double[k * k];
            runCover = new long[k * k];
            runHit = new long[k * k];
            startMemo = new double[k];
            startCover = new long[k];
            startHit = new long[k];
            Arrays.fill(segMemo, Double.NaN);
            Arrays.fill(runMemo, Double.NaN);
            Arrays.fill(startMemo, Double.NaN);
        }

        /** The tracked balls in this mask. */
        List<FloorBall> balls(long mask) {
            List<FloorBall> out = new ArrayList<>();
            for (int j = 0; j < tracked.size(); j++) {
                if ((mask >> j & 1) != 0) {
                    out.add(tracked.get(j));
                }
            }
            return out;
        }

        /** Score of one full aim sequence (indices 1..m), +inf if invalid; what it covers in lastCover. */
        double evaluate(int[] ord) {
            int k = ord.length;
            long cover = 0;
            double total = start(ord[0]);
            if (total == Double.POSITIVE_INFINITY || (startHit[ord[0]] & ~cover) != 0) {
                return Double.POSITIVE_INFINITY;
            }
            cover |= startCover[ord[0]];
            for (int s = 0; s < k; s++) {
                int before = s == 0 ? none : (s == 1 ? 0 : ord[s - 2]);
                int from = s == 0 ? 0 : ord[s - 1];
                int after = s + 1 < k ? ord[s + 1] : none;
                int key = key(before, from, ord[s], after);
                total += segment(key, before, from, ord[s], after);
                if (total == Double.POSITIVE_INFINITY || (segHit[key] & ~cover) != 0) {
                    return Double.POSITIVE_INFINITY;
                }
                cover |= segCover[key];
            }
            int before = k == 1 ? 0 : ord[k - 2];
            int rk = before * (m + 2) + ord[k - 1];
            total += runPast(before, ord[k - 1]);
            if (total == Double.POSITIVE_INFINITY || (runHit[rk] & ~cover) != 0) {
                return Double.POSITIVE_INFINITY;
            }
            cover |= runCover[rk];
            lastCover = cover;
            return Long.bitCount(cover & wanted) > maxBalls ? Double.POSITIVE_INFINITY : total;
        }

        /** The best aim sequence (most balls covered, then cheapest), or null if nothing can be taken. */
        int[] search() {
            int most = Math.min(maxBalls, m);
            order = new int[Math.max(1, most)];
            used = new boolean[m + 1];
            bestOrder = null;
            bestScore = Double.POSITIVE_INFINITY;
            bestCount = 0;
            bestCover = 0;
            potential = Math.min(maxBalls, Long.bitCount(wanted));
            search(0, 0, 0);
            return bestOrder;
        }

        /**
         * order[0..depth-1] chosen. partial and cover hold the start turn and every segment already final (a
         * segment's end tangent needs the point after its end). Each node is also scored as a complete chain.
         */
        private void search(int depth, double partial, long cover) {
            if (depth > 0) {
                complete(depth, partial, cover);
                if (depth == order.length || Long.bitCount(cover & wanted) >= maxBalls) {
                    return;
                }
            }
            for (int i = 1; i <= m; i++) {
                // Skip used aims, and aims whose balls are already taken.
                if (used[i] || (aimBalls[i] & ~cover) == 0) {
                    continue;
                }
                double next;
                long hit;
                long got;
                if (depth == 0) {
                    next = partial + start(i);
                    hit = startHit[i];
                    got = startCover[i];
                } else {
                    // Choosing order[depth] fixes the segment that ends at order[depth - 1].
                    int before = depth == 1 ? none : (depth == 2 ? 0 : order[depth - 3]);
                    int from = depth == 1 ? 0 : order[depth - 2];
                    int key = key(before, from, order[depth - 1], i);
                    next = partial + segment(key, before, from, order[depth - 1], i);
                    hit = segHit[key];
                    got = segCover[key];
                }
                if (next == Double.POSITIVE_INFINITY || (hit & ~cover) != 0) {
                    continue;
                }
                long nextCover = cover | got;
                if (Long.bitCount(nextCover & wanted) > maxBalls) {
                    continue;
                }
                int last = depth == 0 ? 0 : order[depth - 1];
                double bound = next + Math.hypot(px[i] - px[last], py[i] - py[last]) + RUN_PAST_IN;
                // Only once the best already takes all it could may a cheaper bound end the branch.
                // (Ties are kept: a chain scoring the same with fewer aims still wins.)
                if (boundPruning && bestCount >= potential && bound > bestScore + TIE_IN) {
                    continue;
                }
                used[i] = true;
                order[depth] = i;
                search(depth + 1, next, nextCover);
                used[i] = false;
            }
        }

        /** order[0..depth-1] as a finished chain: the open segment to its last aim, then the run past. */
        private void complete(int depth, double partial, long cover) {
            int before = depth == 1 ? none : (depth == 2 ? 0 : order[depth - 3]);
            int from = depth == 1 ? 0 : order[depth - 2];
            int to = order[depth - 1];
            int key = key(before, from, to, none);
            double total = partial + segment(key, before, from, to, none);
            if (total == Double.POSITIVE_INFINITY || (segHit[key] & ~cover) != 0) {
                return;
            }
            long c = cover | segCover[key];
            int rk = from * (m + 2) + to;
            total += runPast(from, to);
            if (total == Double.POSITIVE_INFINITY || (runHit[rk] & ~c) != 0) {
                return;
            }
            c |= runCover[rk];
            int count = Long.bitCount(c & wanted);
            if (count == 0 || count > maxBalls) {
                return;
            }
            // Equal scores (a straight run through collinear aims costs the same as one aim at its end): fewer aims.
            boolean tie = Math.abs(total - bestScore) <= TIE_IN;
            if (count > bestCount || (count == bestCount && !tie && total < bestScore)
                    || (count == bestCount && tie && bestOrder != null && depth < bestOrder.length)) {
                bestCount = count;
                bestScore = total;
                bestCover = c;
                bestOrder = Arrays.copyOf(order, depth);
            }
        }

        private int key(int before, int from, int to, int after) {
            int k = m + 2;
            return ((before * k + from) * k + to) * k + after;
        }

        /** The start turn (if this first aim needs one): its cost, +inf if the sweep hits a wall or the frame. */
        double start(int first) {
            double v = startMemo[first];
            if (Double.isNaN(v)) {
                v = 0;
                pieceCover = 0;
                pieceHit = 0;
                double dx = px[first] - px[0];
                double dy = py[first] - py[0];
                if (Math.hypot(dx, dy) < TINY) {
                    v = Double.POSITIVE_INFINITY;
                } else if (needsStartTurn(heading, dx, dy)) {
                    double sweep = wrap(Math.atan2(dy, dx) - heading);
                    collectNear(px[0] - REACH, px[0] + REACH, py[0] - REACH, py[0] + REACH);
                    for (int s = 0; s <= TURN_SAMPLES && v == 0; s++) {
                        double h = heading + sweep * s / TURN_SAMPLES;
                        if (!fits(px[0], py[0], h)) {
                            v = Double.POSITIVE_INFINITY;
                        } else {
                            touch(px[0], py[0], Math.cos(h), Math.sin(h));
                        }
                    }
                    if (v == 0) {
                        v = TURN_COST_IN_PER_RAD * Math.abs(sweep);
                    }
                }
                startMemo[first] = v;
                startCover[first] = pieceCover;
                startHit[first] = pieceHit;
            }
            return v;
        }

        /** Tangent at point i between before and after (none = the robot's start rule / the last-aim rule). */
        private boolean tangent(int before, int i, int after, double[] out) {
            double dx;
            double dy;
            if (i == 0) {
                // The robot: its heading, or straight at the first aim (after) if that needs a start turn.
                dx = px[after] - px[0];
                dy = py[after] - py[0];
                if (!needsStartTurn(heading, dx, dy)) {
                    out[0] = Math.cos(heading);
                    out[1] = Math.sin(heading);
                    return true;
                }
            } else if (after == none) {
                dx = px[i] - px[before];
                dy = py[i] - py[before];
            } else {
                dx = px[after] - px[before];
                dy = py[after] - py[before];
            }
            double len = Math.hypot(dx, dy);
            if (len < TINY) {
                return false;
            }
            out[0] = dx / len;
            out[1] = dy / len;
            return true;
        }

        /** Bezier from point `from` to `to`: its length + turn cost, +inf if unsafe or degenerate. Memoised. */
        double segment(int key, int before, int from, int to, int after) {
            double v = segMemo[key];
            if (Double.isNaN(v)) {
                v = Double.POSITIVE_INFINITY;
                pieceCover = 0;
                pieceHit = 0;
                double[] t0 = new double[2];
                double[] t1 = new double[2];
                double chord = Math.hypot(px[to] - px[from], py[to] - py[from]);
                if (chord >= TINY && tangent(before, from, to, t0) && tangent(from, to, after, t1)) {
                    double a = HANDLE * chord;
                    controls[0] = px[from];
                    controls[1] = py[from];
                    controls[2] = px[from] + t0[0] * a;
                    controls[3] = py[from] + t0[1] * a;
                    controls[4] = px[to] - t1[0] * a;
                    controls[5] = py[to] - t1[1] * a;
                    controls[6] = px[to];
                    controls[7] = py[to];
                    v = sample(controls);
                }
                segMemo[key] = v;
                segCover[key] = pieceCover;
                segHit[key] = pieceHit;
            }
            return v;
        }

        /** The straight run past the last aim (tangent from the point before): its length, +inf if unsafe. */
        double runPast(int before, int last) {
            int key = before * (m + 2) + last;
            double v = runMemo[key];
            if (Double.isNaN(v)) {
                v = Double.POSITIVE_INFINITY;
                pieceCover = 0;
                pieceHit = 0;
                double[] t = new double[2];
                if (tangent(before, last, none, t)) {
                    double a = HANDLE * RUN_PAST_IN;
                    double ex = px[last] + t[0] * RUN_PAST_IN;
                    double ey = py[last] + t[1] * RUN_PAST_IN;
                    controls[0] = px[last];
                    controls[1] = py[last];
                    controls[2] = px[last] + t[0] * a;
                    controls[3] = py[last] + t[1] * a;
                    controls[4] = ex - t[0] * a;
                    controls[5] = ey - t[1] * a;
                    controls[6] = ex;
                    controls[7] = ey;
                    v = sample(controls);
                }
                runMemo[key] = v;
                runCover[key] = pieceCover;
                runHit[key] = pieceHit;
            }
            return v;
        }

        /** Tracked balls whose centre is inside this box go into near[] (count in nearCount). */
        private int nearCount;

        private void collectNear(double minX, double maxX, double minY, double maxY) {
            nearCount = 0;
            for (int j = 0; j < bx.length; j++) {
                if (bx[j] >= minX && bx[j] <= maxX && by[j] >= minY && by[j] <= maxY) {
                    near[nearCount++] = j;
                }
            }
        }

        /** One robot pose against the near balls: adds to pieceCover / pieceHit (a hit after the take is not one). */
        private void touch(double x, double y, double tx, double ty) {
            for (int n = 0; n < nearCount; n++) {
                int j = near[n];
                long bit = 1L << j;
                if ((pieceCover & bit) != 0) {
                    continue;
                }
                int c = coverage(x, y, tx, ty, bx[j], by[j]);
                if (c == CLEAR) {
                    continue;
                }
                if (c == COVERED && (wanted & bit) != 0) {
                    pieceCover |= bit;
                } else {
                    // Under a bumper, or a ball on the other half in the intake.
                    pieceHit |= bit;
                }
            }
        }

        /**
         * Walk one Bezier at most SAMPLE_IN apart: length + TURN_COST * |heading change|, +inf if any sample fails.
         * Sets pieceCover / pieceHit. Every sample lies in the control points' bounding box, so only balls within
         * REACH of that box can touch the footprint.
         */
        private double sample(double[] c) {
            double minX = Math.min(Math.min(c[0], c[2]), Math.min(c[4], c[6]));
            double maxX = Math.max(Math.max(c[0], c[2]), Math.max(c[4], c[6]));
            double minY = Math.min(Math.min(c[1], c[3]), Math.min(c[5], c[7]));
            double maxY = Math.max(Math.max(c[1], c[3]), Math.max(c[5], c[7]));
            collectNear(minX - REACH, maxX + REACH, minY - REACH, maxY + REACH);
            int steps = BallCurve.steps(c, SAMPLE_IN);
            double length = 0;
            double turned = 0;
            double lastX = 0;
            double lastY = 0;
            double lastH = 0;
            for (int s = 0; s <= steps; s++) {
                double u = (double) s / steps;
                BallCurve.bezier(c, u, p);
                BallCurve.derivative(c, u, d);
                double speed = Math.hypot(d[0], d[1]);
                if (speed < TINY) {
                    return Double.POSITIVE_INFINITY;
                }
                double h = Math.atan2(d[1], d[0]);
                if (!fits(p[0], p[1], h)) {
                    return Double.POSITIVE_INFINITY;
                }
                if (MIN_RADIUS_IN > 0) {
                    BallCurve.second(c, u, dd);
                    if (BallCurve.curvature(d, dd) * MIN_RADIUS_IN > 1) {
                        return Double.POSITIVE_INFINITY;
                    }
                }
                touch(p[0], p[1], d[0] / speed, d[1] / speed);
                if (s > 0) {
                    length += Math.hypot(p[0] - lastX, p[1] - lastY);
                    turned += Math.abs(wrap(h - lastH));
                }
                lastX = p[0];
                lastY = p[1];
                lastH = h;
            }
            return length + TURN_COST_IN_PER_RAD * turned;
        }
    }
}
