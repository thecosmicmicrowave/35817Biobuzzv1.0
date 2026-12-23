package org.firstinspires.ftc.teamcode.vision;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Field;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.Comparator;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * Which floor balls to take and the one smooth curve that takes them (see {@link BallCurve}).
 * <p>
 * The curve runs through a few AIM points (ball centres, points on the robot's heading line level with a ball, or the
 * midpoint of two balls side by side) without stopping, intake leading (heading = the curve tangent). A ball is taken
 * when the curve sweeps it into the intake: at some sample its centre is between the robot centre and the front bumper
 * and wholly inside the INTAKE_WIDTH_IN opening ({@link #coverage}). So one aim can take a whole column of balls. The
 * run ends as soon as the front bumper is END_PAST_IN past the last ball it takes: part-way along the last aim's
 * Bezier, or a short straight extension past it.
 * <p>
 * Tangents: at the robot, either its heading (no turn; not allowed past START_TURN_DEG) or straight at the first aim
 * after a turn in place; both are tried and the cheaper safe one kept. At each aim, the direction from the point
 * before to the point after; at the last aim, the direction from the point before. Cubic Beziers with handles
 * HANDLE * the chord, so the joints are smooth.
 * <p>
 * Search: every sequence of up to maxBalls aims. Best = most balls taken (never more than maxBalls, grab-zone takes
 * included: holding more is over-possession), then fewest grab-zone takes, then the lowest score = curve length + TURN_COST_IN_PER_RAD * every radian the heading turns (along
 * the curve and in the start turn). A chain is out if any sample puts the robot centre over the centre line, the
 * footprint within WALL_MARGIN_IN of a wall or on the hive frame, bends tighter than MIN_RADIUS_IN, or the start turn
 * sweeps through a wall or the frame; or if any seen ball enters the footprint before it is in the intake (a bumper
 * would push it), or a ball on the other half enters the intake. Red plans as blue rotated 180 deg about the field
 * centre.
 * <p>
 * Back-ups (Fix 10, plan() only): a stage may start with a straight back-up of BACKUP_OPTIONS_IN inches (robot drives
 * backward, heading kept) before its turn in place and curve; checked like the rest (backupClear()), scored as its
 * length + BACKUP_COST_IN. The stage then plans from where the back-up ends, so its heading-line aims and turn are
 * from there.
 * <p>
 * Nectar (the plan() / rest() / whyNot() overloads taking a nectar list) is an obstacle only, never aimed at or taken:
 * any pose of a chain (start-turn sweep, curve samples, run-past extension, back-ups) whose footprint comes within
 * NECTAR_RADIUS_IN + NECTAR_MARGIN_IN of a nectar centre, on either half, makes the chain unsafe (as a wall would);
 * where the robot stops or turns in place the footprint reaches GRAB_AHEAD_IN further forward (nectarClear()).
 */
@Configurable
public final class BallPicker {

    /**
     * Balls closer than this are one ball (two reads of one ball). Must stay under the 2.8 in between two touching
     * balls' centres: it was 3 until Fix 9, which merged a touching cluster the tracker had split back into one ball.
     */
    public static double MERGE_IN = 2;
    /** A ball must be this far inside our half. */
    public static double HALF_MARGIN_IN = 2;
    /** The footprint stays this far inside the walls (bumper clearance). */
    public static double WALL_MARGIN_IN = 1.0;
    /** Most balls one pickup takes. */
    public static int MAX_BALLS = 4;
    /** The run ends when the front bumper is this far past the last ball it takes. */
    public static double END_PAST_IN = 3;
    /** First aim further than this off the robot's heading: the robot must turn in place to face it first. */
    public static double START_TURN_DEG = 45;
    /** Bezier handle length as a fraction of the chord between two points. */
    public static double HANDLE = 0.35;
    /** Score: inches of curve one radian of heading change is worth. */
    public static double TURN_COST_IN_PER_RAD = 12;
    /** Tightest turn radius allowed anywhere on the curve: the real heading lags in tighter bends. */
    public static double MIN_RADIUS_IN = 12;
    /** Intake opening width. A ball is taken when it passes the front bumper wholly inside the opening. */
    public static double INTAKE_WIDTH_IN = 12.75;
    /** Let a ball overhang the opening edge by this much and still count as taken (0 = the whole ball inside). */
    public static double EDGE_GRAB_IN = 0;

    /**
     * The grab zone: where the robot stops (each stage's end) or turns in place (a stage's start turn) with the intake
     * running, a ball centre inside the opening (openingHalfWidth) and up to this far ahead of the front bumper is
     * pulled in too (roller reach + coast at PICKUP_PCT + the AFTER_MS intake). Such balls count as taken: in the
     * hopper count (a plan may not exceed maxBalls with them) and as covered. The robot has no ball sensors.
     */
    public static double GRAB_AHEAD_IN = 6;

    /**
     * Nectar (red_nectar / blue_nectar) jams the intake: no pose of a plan may bring the footprint rectangle within
     * BallGeometry.NECTAR_RADIUS_IN + this of a nectar centre, inches (any half). Where the robot stops or turns in
     * place with the intake running, the footprint reaches GRAB_AHEAD_IN further forward (the rollers' reach). Curve
     * samples are at most SAMPLE_IN apart, so between two the footprint moves well under this margin.
     */
    public static double NECTAR_MARGIN_IN = 2.0;

    /**
     * The robot at (x, y) facing `heading` (radians), its footprint reaching frontIn ahead of the centre (Field
     * ROBOT_FRONT_IN, or + GRAB_AHEAD_IN where it stops or turns in place), keeps every nectar centre at least
     * NECTAR_RADIUS_IN + NECTAR_MARGIN_IN from the footprint rectangle (circle against rectangle, not its bounding box).
     */
    public static boolean nectarClear(double x, double y, double heading, double frontIn, List<FloorBall> nectar) {
        if (nectar.isEmpty()) {
            return true;
        }
        double[] nx = new double[nectar.size()];
        double[] ny = new double[nectar.size()];
        for (int i = 0; i < nx.length; i++) {
            nx[i] = nectar.get(i).x;
            ny[i] = nectar.get(i).y;
        }
        return nectarClear(x, y, Math.cos(heading), Math.sin(heading), frontIn, nx, ny, nx.length);
    }

    /** nectarClear() on arrays (no allocation), the robot facing the unit vector (tx, ty). */
    static boolean nectarClear(double x, double y, double tx, double ty, double frontIn, double[] nx, double[] ny,
                               int n) {
        double clear = nectarClearance();
        double far = Math.hypot(Math.max(frontIn, Field.ROBOT_BACK_IN), Field.ROBOT_SIDE_IN) + clear;
        for (int i = 0; i < n; i++) {
            double dx = nx[i] - x;
            double dy = ny[i] - y;
            if (dx * dx + dy * dy > far * far) {
                continue;
            }
            double forward = dx * tx + dy * ty;
            double left = Math.abs(dy * tx - dx * ty);
            double ex = forward > frontIn ? forward - frontIn
                    : (forward < -Field.ROBOT_BACK_IN ? -Field.ROBOT_BACK_IN - forward : 0);
            double ey = Math.max(0, left - Field.ROBOT_SIDE_IN);
            if (ex * ex + ey * ey < clear * clear) {
                return false;
            }
        }
        return true;
    }

    /** How far a nectar centre must stay from the footprint: NECTAR_RADIUS_IN + NECTAR_MARGIN_IN, inches. */
    private static double nectarClearance() {
        return BallGeometry.NECTAR_RADIUS_IN + NECTAR_MARGIN_IN;
    }

    /** Where the robot stops or turns in place, the footprint reaches this far ahead (front bumper + grab zone). */
    private static double grabFront() {
        return Field.ROBOT_FRONT_IN + Math.max(0, GRAB_AHEAD_IN);
    }

    /**
     * The ball (bx, by) is in the grab zone of the robot at (x, y) facing the unit vector (tx, ty): more than
     * ROBOT_FRONT_IN and at most ROBOT_FRONT_IN + GRAB_AHEAD_IN ahead of the centre, within openingHalfWidth() of the
     * centre line (the same lateral rule as coverage()).
     */
    public static boolean inGrabZone(double x, double y, double tx, double ty, double bx, double by) {
        double dx = bx - x;
        double dy = by - y;
        double forward = dx * tx + dy * ty;
        if (forward <= Field.ROBOT_FRONT_IN || forward > Field.ROBOT_FRONT_IN + GRAB_AHEAD_IN) {
            return false;
        }
        return Math.abs(dy * tx - dx * ty) <= openingHalfWidth();
    }

    /** coverage(): the ball is clear of the robot. */
    public static final int CLEAR = 0;
    /** coverage(): the ball is in the intake (front bumper passed over it, wholly inside the opening). */
    public static final int COVERED = 1;
    /** coverage(): the ball centre is inside the footprint but not in the intake (a bumper would push it). */
    public static final int HIT = 2;

    /** whyNot(): the ball is on the other alliance's half. */
    public static final String WHY_OTHER_HALF = "other half";
    /** whyNot(): no aim at this ball can be driven (wall, frame, centre line, radius). */
    public static final String WHY_UNREACHABLE = "unreachable";
    /** whyNot(): every pass at this ball pushes another ball with a bumper. */
    public static final String WHY_BUMPED = "bumped";
    /** whyNot(): every pass at this ball also sweeps up more balls than maxBalls. */
    public static final String WHY_OVER_MAX = "over max";
    /** whyNot(): it could be taken, but another plan took more balls or was cheaper. */
    public static final String WHY_NOT_BEST = "not in best plan";
    /** whyNot(): it could be taken but for the nectar seen (every pass at it comes too close to one). */
    public static final String WHY_NECTAR = "nectar";

    /** Most stages (curves) one pickup may take to reach maxBalls when one curve cannot take them all. */
    public static int MAX_STAGES = 3;
    /** First-stage curves tried when one curve falls short (each the best for its set of balls). */
    public static int STAGE1_CANDIDATES = 5;

    /**
     * Fix 10: straight back-ups (inches, robot drives backward along its heading) a stage may start with, before its
     * turn in place and curve. 0 (no back-up) is always tried as well; values <= 0 here are ignored.
     */
    public static double[] BACKUP_OPTIONS_IN = {6, 12};
    /** Score for a back-up: its length plus this (the stop and reverse). */
    public static double BACKUP_COST_IN = 6;

    /**
     * A straight back-up of `in` inches from `from` (driving backward, heading kept) is safe: at every pose at most
     * SAMPLE_IN / FINE apart, the footprint fits the field (centre line, walls with WALL_MARGIN_IN, hive frame; not in
     * practice mode) and no ball still on the floor (any half) is inside the footprint. The intake faces forward, so
     * nothing is taken while backing: a ball anywhere in the footprint is a push. Blue only.
     */
    static boolean backupClear(Pose from, double in, List<FloorBall> floor) {
        return backupClear(from, in, floor, Collections.<FloorBall>emptyList());
    }

    /** As above, and no point of the back-up comes within the nectar clearance of a nectar (nectarClear()). */
    static boolean backupClear(Pose from, double in, List<FloorBall> floor, List<FloorBall> nectar) {
        double h = from.heading();
        double tx = Math.cos(h);
        double ty = Math.sin(h);
        double[][] n = arrays(nectar);
        // FINE points per BallCurve.backupSamples() gap (those are a subset): the same push as the safety check, finer.
        int steps = FINE * Math.max(1, (int) Math.ceil(in / SAMPLE_IN));
        for (int s = 0; s <= steps; s++) {
            double back = in * s / steps;
            double x = from.x() - tx * back;
            double y = from.y() - ty * back;
            if (!fits(x, y, h) || !nectarClear(x, y, tx, ty, Field.ROBOT_FRONT_IN, n[0], n[1], n[0].length)) {
                return false;
            }
            for (FloorBall b : floor) {
                if (coverage(x, y, tx, ty, b.x, b.y) != CLEAR) {
                    return false;
                }
            }
        }
        return true;
    }

    /** The back-up lengths to try: 0, then each BACKUP_OPTIONS_IN above 0 once. */
    private static List<Double> backupOptions() {
        List<Double> out = new ArrayList<>();
        out.add(0.0);
        for (double b : BACKUP_OPTIONS_IN) {
            if (b > TINY && !out.contains(b)) {
                out.add(b);
            }
        }
        return out;
    }

    /**
     * Blue: stageCurves() from `from` after a straight back-up of `in` inches (0 = none): empty if the back-up is not
     * backupClear() against the floor balls; else each curve starts where the back-up ends and carries it (its score
     * + in + BACKUP_COST_IN).
     */
    private static List<BallCurve> backedCurves(Pose from, double in, List<FloorBall> seen, List<FloorBall> floor,
                                                List<FloorBall> nectar, int most, int k) {
        if (in <= TINY) {
            return stageCurves(from, seen, nectar, most, k);
        }
        List<BallCurve> out = new ArrayList<>();
        if (!backupClear(from, in, floor, nectar)) {
            return out;
        }
        Pose backed = new Pose(from.x() - Math.cos(from.heading()) * in, from.y() - Math.sin(from.heading()) * in,
                from.heading());
        for (BallCurve c : stageCurves(backed, seen, nectar, most, k)) {
            out.add(c.withBackup(in, in + BACKUP_COST_IN));
        }
        return out;
    }

    /**
     * Blue: the best next stage from `from` over the balls still on the floor with `most` room: no back-up first; only
     * if that takes fewer than the room (or nothing), each back-up option too. Best = most balls, then fewest
     * grab-zone takes, then the lowest score (back-up included). Null if nothing can be taken.
     */
    private static BallCurve nextStage(Pose from, List<FloorBall> floor, List<FloorBall> nectar, int most,
                                       boolean backups) {
        BallCurve best = null;
        for (double in : backupOptions()) {
            if (in > TINY && (!backups || (best != null && best.covered().size() >= most))) {
                break;
            }
            List<BallCurve> c = backedCurves(from, in, floor, floor, nectar, most, 1);
            if (c.isEmpty() || c.get(0).covered().isEmpty()) {
                continue;
            }
            if (best == null || betterStage(c.get(0), best)) {
                best = c.get(0);
            }
        }
        return best;
    }

    /** Most balls, then fewest grab-zone takes, then the lowest score. */
    private static boolean betterStage(BallCurve a, BallCurve b) {
        if (a.covered().size() != b.covered().size()) {
            return a.covered().size() > b.covered().size();
        }
        if (a.grabbed().size() != b.grabbed().size()) {
            return a.grabbed().size() < b.grabbed().size();
        }
        return a.cost() < b.cost() - TIE_IN;
    }

    /** Tests only: false turns off the lower-bound pruning (same answer, every sequence walked). */
    static boolean boundPruning = true;

    /** Safety samples are at most this far apart along the curve. */
    public static final double SAMPLE_IN = 1;
    /**
     * Fix 10 follow-up: near a ball the planner also checks for pushes at FINE - 1 points between two samples (so at
     * most SAMPLE_IN / FINE = 0.25 in apart). The samples themselves are a subset of these and are exactly the points
     * BallCurve.samples() gives (what Replanner's safety check walks), so the planner sees every push the safety
     * check would, and brushes shorter than SAMPLE_IN too.
     */
    static final int FINE = 4;
    /** "Near a ball": a ball within this of a sample (REACH + the gap to the next sample + 1 in). */
    private static final double FINE_NEAR_IN = Math.hypot(Math.max(Field.ROBOT_FRONT_IN, Field.ROBOT_BACK_IN),
            Field.ROBOT_SIDE_IN) + SAMPLE_IN + 1;
    /** Ball-centre aims: the nearest this many that a one-aim curve can reach. */
    static final int MAX_CANDIDATES = 8;
    /** All aims (centres first, then heading-line aims, then side-by-side midpoints). */
    static final int MAX_AIMS = 10;
    /** Balls checked for coverage and bumps (a bit each in a long). */
    private static final int MAX_TRACKED = 63;
    private static final int TURN_SAMPLES = 12;
    private static final double TINY = 1e-6;
    /** A turn first is only worth trying when the first aim is more than this off the heading. */
    private static final double MIN_TURN_RAD = Math.toRadians(1);
    /** Scores this close are equal (sampling noise); the chain with fewer aims wins. */
    private static final double TIE_IN = 1e-3;
    /**
     * More heading change than this between two samples (at most SAMPLE_IN apart) is a cusp: the curve doubles back
     * on itself (collinear controls, so the curvature test sees a straight line and passes it). A real cusp flips the
     * heading about 180 deg in one sample; a MIN_RADIUS_IN bend turns about 5 deg per inch. Found in Fix 7: a chain up
     * a row then back to a point behind its last aim "reversed in place" through a ball.
     */
    private static final double CUSP_RAD = Math.toRadians(90);
    /** The end of a run never comes sooner than this along its last piece. */
    private static final double MIN_END_IN = 0.5;
    /** Longest straight extension past the last aim. */
    private static final double MAX_EXTENSION_IN = 20;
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

    /**
     * Practice tiles, no real field: ignore the virtual field (centre line, walls, hive frame). Only Floor Pickup Test
     * sets it; it is reset at the end of that OpMode and at every auto's start. Ball bumping is still checked.
     */
    public static boolean practice = false;

    /** The ball is HALF_MARGIN_IN or more inside our half. */
    public static boolean ballOnOurHalf(Alliance alliance, double x) {
        if (practice) {
            return true;
        }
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
     * walls with WALL_MARGIN_IN and clear of the obstacles (hive rails, flowers) at every one of TURN_SAMPLES + 1
     * headings (the same rule as the planner's start-turn sweep). Alliance-free: the walls and obstacles are symmetric.
     */
    public static boolean turnClear(double x, double y, double from, double to) {
        if (practice) {
            return true;
        }
        double sweep = wrap(to - from);
        for (int s = 0; s <= TURN_SAMPLES; s++) {
            if (!footprintFits(x, y, from + sweep * s / TURN_SAMPLES)) {
                return false;
            }
        }
        return true;
    }

    /**
     * turnClear(), and (practice or not) the footprint keeps the nectar clearance (nectarClear(), front bumper only:
     * the intake is not running) at every one of 3 x TURN_SAMPLES + 1 headings. For the scan sweep.
     */
    public static boolean turnClear(double x, double y, double from, double to, List<FloorBall> nectar) {
        if (!turnClear(x, y, from, to)) {
            return false;
        }
        if (nectar.isEmpty()) {
            return true;
        }
        double[][] n = arrays(nectar);
        double sweep = wrap(to - from);
        int steps = 3 * TURN_SAMPLES;
        for (int s = 0; s <= steps; s++) {
            double h = from + sweep * s / steps;
            if (!nectarClear(x, y, Math.cos(h), Math.sin(h), Field.ROBOT_FRONT_IN, n[0], n[1], n[0].length)) {
                return false;
            }
        }
        return true;
    }

    /** {xs, ys} of these balls. */
    private static double[][] arrays(List<FloorBall> balls) {
        double[][] out = new double[2][balls.size()];
        for (int i = 0; i < balls.size(); i++) {
            out[0][i] = balls.get(i).x;
            out[1][i] = balls.get(i).y;
        }
        return out;
    }

    /**
     * The whole pickup, four balls first: the best single curve if it takes all it could (min(maxBalls, MAX_BALLS),
     * or every ball on our half if fewer); else up to MAX_STAGES curves. Stage 1 is each of the STAGE1_CANDIDATES best
     * first curves (the best for each set of balls it takes, most balls then cheapest); every later stage starts
     * where the one before ended, facing the way it ended (it may turn in place first), and is the best curve over the
     * balls still on the floor with the hopper room left. Taken balls leave the floor; no stage may push a ball that
     * is still there. Best plan: most balls (never more than maxBalls), then fewest grab-zone takes, then fewest
     * stages, then lowest total score (see better()). Red is blue rotated.
     */
    public static BallPlan plan(Pose robot, List<FloorBall> seen, Alliance alliance, int maxBalls) {
        return plan(robot, seen, alliance, maxBalls, false, true);
    }

    /**
     * As above, the INITIAL plan of a pickup (the 4-argument plan() is this): firstBackup = false, laterBackups = true.
     * <p>
     * firstBackup: stage 1 may start with a back-up. Off for the initial plan (Fix 10 follow-up: the camera has never
     * seen the floor behind the robot, so an unseen ball or robot there could not be rejected); on for a re-plan
     * mid-drive (the robot just drove over that floor; balls the tracker knows behind are still rejected).
     * laterBackups: stages after the first may start with one (off when Replanner left balls out of the plan for being
     * under the robot already: backing away could uncover them).
     * <p>
     * Back-ups (BACKUP_OPTIONS_IN): when the best single curve without one falls short, stage 1 is also tried after
     * each back-up from the robot (its own STAGE1_CANDIDATES each; only with firstBackup); every later stage tries each
     * back-up only when the stage without one takes fewer than the room left. A back-up costs its length +
     * BACKUP_COST_IN, so it is only kept when it lets the plan take more balls or is cheaper.
     */
    public static BallPlan plan(Pose robot, List<FloorBall> seen, Alliance alliance, int maxBalls, boolean firstBackup,
                                boolean laterBackups) {
        return plan(robot, seen, Collections.<FloorBall>emptyList(), alliance, maxBalls, firstBackup, laterBackups);
    }

    /** The initial plan (firstBackup = false, laterBackups = true), staying clear of this nectar. */
    public static BallPlan plan(Pose robot, List<FloorBall> seen, List<FloorBall> nectar, Alliance alliance,
                                int maxBalls) {
        return plan(robot, seen, nectar, alliance, maxBalls, false, true);
    }

    /**
     * As above, also staying clear of this nectar (any half): never aimed at or taken, and no pose of the plan (back-
     * ups, start turns, curve samples, stops) may come within the nectar clearance of one (nectarClear(), with the
     * grab zone added where the robot stops or turns in place). A chain that would is unsafe, like one into a wall.
     */
    public static BallPlan plan(Pose robot, List<FloorBall> seen, List<FloorBall> nectar, Alliance alliance,
                                int maxBalls, boolean firstBackup, boolean laterBackups) {
        if (alliance == Alliance.RED) {
            return planBlue(Field.rotate180(robot), rotate(seen), rotate(nectar), maxBalls, firstBackup, laterBackups)
                    .rotate180();
        }
        return planBlue(robot, seen, nectar, maxBalls, firstBackup, laterBackups);
    }

    private static BallPlan planBlue(Pose robot, List<FloorBall> seen, List<FloorBall> nectar, int maxBalls,
                                     boolean firstBackup, boolean backups) {
        int most = Math.min(maxBalls, MAX_BALLS);
        if (most <= 0) {
            return BallPlan.EMPTY;
        }
        List<FloorBall> all = tracked(robot, seen);
        int wanted = 0;
        for (FloorBall b : all) {
            if (ballOnOurHalf(Alliance.BLUE, b.x)) {
                wanted++;
            }
        }
        int enough = Math.min(most, wanted);
        int k1 = Math.max(1, STAGE1_CANDIDATES);
        List<BallCurve> firsts = stageCurves(robot, all, nectar, most, k1);
        BallPlan best = firsts.isEmpty() ? BallPlan.EMPTY : BallPlan.of(firsts.get(0));
        if (!firsts.isEmpty() && (firsts.get(0).covered().size() >= enough || MAX_STAGES <= 1)) {
            return best;
        }
        best = staged(firsts, best, all, nectar, most, enough, backups);
        // Back-ups before stage 1 (re-plans only) only when no plan without one takes enough: for more balls only,
        // and the extra stage-1 search (3x) runs only when it can help.
        if (firstBackup && best.covered().size() < enough) {
            List<BallCurve> backed = new ArrayList<>();
            for (double in : backupOptions()) {
                if (in > TINY) {
                    backed.addAll(backedCurves(robot, in, all, all, nectar, most, k1));
                }
            }
            best = staged(backed, best, all, nectar, most, enough, backups);
        }
        return best;
    }

    /** Each first stage followed by greedy next stages (nextStage) up to MAX_STAGES; the best of them and `best`. */
    private static BallPlan staged(List<BallCurve> firsts, BallPlan best, List<FloorBall> all,
                                   List<FloorBall> nectar, int most, int enough, boolean backups) {
        for (BallCurve first : firsts) {
            List<BallCurve> stages = new ArrayList<>();
            stages.add(first);
            List<FloorBall> left = without(all, first.covered());
            int taken = first.covered().size();
            while (stages.size() < MAX_STAGES && taken < enough) {
                BallCurve last = stages.get(stages.size() - 1);
                BallCurve next = nextStage(last.end(), left, nectar, most - taken, backups);
                if (next == null) {
                    break;
                }
                stages.add(next);
                left = without(left, next.covered());
                taken += next.covered().size();
            }
            BallPlan candidate = new BallPlan(stages);
            if (better(candidate, best, most)) {
                best = candidate;
            }
        }
        return best;
    }

    /**
     * Most balls (never more than maxBalls: compareCounts), then fewest grab-zone takes (see GRAB_AHEAD_IN), then
     * fewest stages (a back-up before stage 1 counts as one more: stops()), then the lowest score.
     */
    private static boolean better(BallPlan a, BallPlan b, int maxBalls) {
        int byCount = compareCounts(a.covered().size(), b.covered().size(), maxBalls);
        if (byCount != 0) {
            return byCount > 0;
        }
        int ga = grabs(a);
        int gb = grabs(b);
        if (ga != gb) {
            return ga < gb;
        }
        if (stops(a) != stops(b)) {
            return stops(a) < stops(b);
        }
        return a.cost() < b.cost() - TIE_IN;
    }

    /**
     * The stage count, plus one if stage 1 starts with a back-up (Fix 10: a stop and reverse of its own, like a stage
     * boundary; a later stage's back-up comes at a stop that is already there). So backing up first never wins on
     * "fewer stages" alone: it must take more balls or be cheaper.
     */
    private static int stops(BallPlan plan) {
        return plan.stageCount() + (plan.isEmpty() || plan.stages().get(0).backup() <= 0 ? 0 : 1);
    }

    /**
     * The first key of the planner's order for a pickup taking takenA vs takenB balls (grab-zone takes included) with
     * room for maxBalls. More than maxBalls is never allowed (holding 5 is over-possession, a yellow card): such a
     * count ranks below every allowed one, however few. Among allowed counts, more first. Above 0: A ranks above B;
     * 0: equal (both allowed and the same, or both over).
     */
    public static int compareCounts(int takenA, int takenB, int maxBalls) {
        boolean okA = takenA <= maxBalls;
        boolean okB = takenB <= maxBalls;
        if (okA != okB) {
            return okA ? 1 : -1;
        }
        return okA ? Integer.compare(takenA, takenB) : 0;
    }

    /** What the rest of a plan does against some balls (see rest()). */
    public static final class Rest {
        /** Balls it takes (the opening, or a grab zone where it turns in place or stops), in order. */
        public final List<FloorBall> taken;
        /** Balls it pushes before taking them (under a bumper), or a ball on the other half it would take. */
        public final List<FloorBall> bumped;
        /** Nectar it comes within the nectar clearance of (nectarClear()), in order. */
        public final List<FloorBall> nectar;

        Rest(List<FloorBall> taken, List<FloorBall> bumped, List<FloorBall> nectar) {
            this.taken = Collections.unmodifiableList(taken);
            this.bumped = Collections.unmodifiableList(bumped);
            this.nectar = Collections.unmodifiableList(nectar);
        }
    }

    /**
     * The rest of this plan, from sample fromSample of stage `stage` on (the samples of BallCurve.samples(); every
     * later stage whole), judged against these balls with the planner's rules: at each sample a ball whose centre is
     * in the opening is taken, one elsewhere in the footprint is pushed; where a stage turns in place (only if its
     * start is still ahead) and where it stops, the grab zone takes too. A ball counts once (taken or pushed, first
     * come). A ball on the other half in the opening or grab zone is pushed. A stage's back-up (only if its start is
     * still ahead) takes nothing and pushes any ball in the footprint. For Replanner's safety check.
     */
    public static Rest rest(BallPlan plan, int stage, int fromSample, List<FloorBall> balls, Alliance alliance) {
        return rest(plan, stage, fromSample, false, balls, alliance);
    }

    /** As above; backupDone: stage `stage` has already done its back-up (later stages still walk theirs). */
    public static Rest rest(BallPlan plan, int stage, int fromSample, boolean backupDone, List<FloorBall> balls,
                            Alliance alliance) {
        return rest(plan, stage, fromSample, backupDone, balls, Collections.<FloorBall>emptyList(), alliance);
    }

    /**
     * As above, and the nectar the rest comes too close to (Rest.nectar): at the same poses, the footprint against
     * the nectar clearance (nectarClear()), with the grab zone added where it turns in place and where it stops.
     */
    public static Rest rest(BallPlan plan, int stage, int fromSample, boolean backupDone, List<FloorBall> balls,
                            List<FloorBall> nectar, Alliance alliance) {
        List<FloorBall> left = new ArrayList<>(balls);
        List<FloorBall> taken = new ArrayList<>();
        List<FloorBall> bumped = new ArrayList<>();
        List<FloorBall> nectarLeft = new ArrayList<>(nectar);
        List<FloorBall> touched = new ArrayList<>();
        double front = Field.ROBOT_FRONT_IN;
        double grabFront = grabFront();
        List<BallCurve> stages = plan.stages();
        for (int k = Math.max(0, stage); k < stages.size(); k++) {
            BallCurve c = stages.get(k);
            int from = k == stage ? Math.max(0, fromSample) : 0;
            if (from == 0 && !(k == stage && backupDone)) {
                // The back-up (if any, and still ahead): nothing is taken backing, any ball in the footprint is pushed.
                for (Pose p : c.backupSamples()) {
                    double tx = Math.cos(p.heading());
                    double ty = Math.sin(p.heading());
                    restNectar(p.x(), p.y(), p.heading(), front, nectarLeft, touched);
                    for (int i = 0; i < left.size(); i++) {
                        FloorBall b = left.get(i);
                        if (coverage(p.x(), p.y(), tx, ty, b.x, b.y) != CLEAR) {
                            bumped.add(b);
                            left.remove(i--);
                        }
                    }
                }
            }
            if (c.startTurn() && from == 0) {
                Pose s = c.start();
                double h0 = c.robotHeading();
                double sweep = wrap(s.heading() - h0);
                int steps = 3 * TURN_SAMPLES;
                for (int i = 0; i <= steps; i++) {
                    restPose(s.x(), s.y(), h0 + sweep * i / steps, true, alliance, left, taken, bumped);
                    restNectar(s.x(), s.y(), h0 + sweep * i / steps, grabFront, nectarLeft, touched);
                }
            }
            List<Pose> samples = c.samples();
            for (int i = from; i < samples.size(); i++) {
                Pose p = samples.get(i);
                restPose(p.x(), p.y(), p.heading(), false, alliance, left, taken, bumped);
                restNectar(p.x(), p.y(), p.heading(), front, nectarLeft, touched);
            }
            Pose e = c.end();
            restPose(e.x(), e.y(), e.heading(), true, alliance, left, taken, bumped);
            restNectar(e.x(), e.y(), e.heading(), grabFront, nectarLeft, touched);
        }
        return new Rest(taken, bumped, touched);
    }

    /** Moves each nectar of `left` too close to the robot at (x, y, h) (footprint reaching frontIn) to `touched`. */
    private static void restNectar(double x, double y, double h, double frontIn, List<FloorBall> left,
                                   List<FloorBall> touched) {
        if (left.isEmpty()) {
            return;
        }
        double tx = Math.cos(h);
        double ty = Math.sin(h);
        double[] nx = new double[1];
        double[] ny = new double[1];
        for (int i = 0; i < left.size(); i++) {
            nx[0] = left.get(i).x;
            ny[0] = left.get(i).y;
            if (!nectarClear(x, y, tx, ty, frontIn, nx, ny, 1)) {
                touched.add(left.remove(i--));
            }
        }
    }

    private static void restPose(double x, double y, double h, boolean grab, Alliance alliance,
                                 List<FloorBall> left, List<FloorBall> taken, List<FloorBall> bumped) {
        double tx = Math.cos(h);
        double ty = Math.sin(h);
        for (int i = 0; i < left.size(); i++) {
            FloorBall b = left.get(i);
            int c = coverage(x, y, tx, ty, b.x, b.y);
            boolean ours = ballOnOurHalf(alliance, b.x);
            List<FloorBall> into;
            if (c == COVERED) {
                into = ours ? taken : bumped;
            } else if (c == HIT) {
                into = bumped;
            } else if (grab && inGrabZone(x, y, tx, ty, b.x, b.y)) {
                into = ours ? taken : bumped;
            } else {
                continue;
            }
            into.add(b);
            left.remove(i--);
        }
    }

    private static int grabs(BallPlan plan) {
        int n = 0;
        for (BallCurve s : plan.stages()) {
            n += s.grabbed().size();
        }
        return n;
    }

    /** These balls less the taken ones. */
    private static List<FloorBall> without(List<FloorBall> balls, List<FloorBall> taken) {
        List<FloorBall> out = new ArrayList<>();
        for (FloorBall b : balls) {
            if (!near(taken, b, TINY)) {
                out.add(b);
            }
        }
        return out;
    }

    /**
     * Blue: up to k single curves from robot over these balls taking at most `most`, the best for each set of balls
     * taken, most balls then cheapest first. k = 1 is routeBlue.
     */
    private static List<BallCurve> stageCurves(Pose robot, List<FloorBall> seen, List<FloorBall> nectar, int most,
                                               int k) {
        List<BallCurve> out = new ArrayList<>();
        if (most <= 0) {
            return out;
        }
        List<FloorBall> aims = aims(robot, seen);
        if (aims.isEmpty()) {
            return out;
        }
        Planner planner = new Planner(robot, aims, tracked(robot, seen), nectar, most);
        planner.collect = k > 1;
        int[] best = planner.search();
        if (best == null) {
            return out;
        }
        out.add(build(robot, ordered(aims, best), planner.bestTurn, planner.bestCut, planner.bestExt,
                planner.bestScore, planner.balls(planner.bestCover), planner.balls(planner.bestGrab)));
        if (k > 1) {
            List<Planner.Chain> chains = new ArrayList<>(planner.chains.values());
            Collections.sort(chains, new Comparator<Planner.Chain>() {
                @Override
                public int compare(Planner.Chain a, Planner.Chain b) {
                    if (a.count != b.count) {
                        return Integer.compare(b.count, a.count);
                    }
                    int ga = Long.bitCount(a.grab);
                    int gb = Long.bitCount(b.grab);
                    return ga != gb ? Integer.compare(ga, gb) : Double.compare(a.score, b.score);
                }
            });
            for (Planner.Chain c : chains) {
                if (out.size() >= k) {
                    break;
                }
                if (c.cover == planner.bestCover) {
                    continue;
                }
                out.add(build(robot, ordered(aims, c.order), c.turn, c.cut, c.ext, c.score, planner.balls(c.cover),
                        planner.balls(c.grab)));
            }
        }
        return out;
    }

    private static List<FloorBall> ordered(List<FloorBall> aims, int[] order) {
        List<FloorBall> out = new ArrayList<>();
        for (int i : order) {
            out.add(aims.get(i - 1));
        }
        return out;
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

    /**
     * For each seen ball (same order), why the plan does not take it, or "" if it does: WHY_OTHER_HALF; WHY_UNREACHABLE
     * (no aim at it can be driven); else the best a single pass aimed at it can do alone: WHY_NOT_BEST (it could be
     * taken), WHY_OVER_MAX (it would sweep more than maxBalls), WHY_BUMPED (it would push another ball). For
     * telemetry: run once per plan.
     */
    public static List<String> whyNot(Pose robot, List<FloorBall> seen, Alliance alliance, int maxBalls,
                                      BallCurve plan) {
        return whyNot(robot, seen, alliance, maxBalls, plan.covered());
    }

    /** whyNot() for a whole (possibly multi-stage) plan: covered = every ball it takes. */
    public static List<String> whyNot(Pose robot, List<FloorBall> seen, Alliance alliance, int maxBalls,
                                      List<FloorBall> covered) {
        return whyNot(robot, seen, Collections.<FloorBall>emptyList(), alliance, maxBalls, covered);
    }

    /**
     * whyNot() with this nectar seen: a ball whose best single pass does worse with the nectar than without it is
     * WHY_NECTAR (the nectar took that option away). The passes without nectar are only tried for such balls.
     */
    public static List<String> whyNot(Pose robot, List<FloorBall> seen, List<FloorBall> nectar, Alliance alliance,
                                      int maxBalls, List<FloorBall> covered) {
        if (alliance == Alliance.RED) {
            return whyNot(Field.rotate180(robot), rotate(seen), rotate(nectar), Alliance.BLUE, maxBalls,
                    rotate(covered));
        }
        List<FloorBall> tracked = tracked(robot, seen);
        List<FloorBall> aims = aims(robot, seen);
        int most = Math.min(maxBalls, MAX_BALLS);
        List<String> out = new ArrayList<>();
        for (FloorBall b : seen) {
            if (near(covered, b, MERGE_IN)) {
                out.add("");
            } else if (!ballOnOurHalf(Alliance.BLUE, b.x)) {
                out.add(WHY_OTHER_HALF);
            } else {
                int best = bestPass(robot, aims, tracked, nectar, most, b);
                if (best != Planner.OK && !nectar.isEmpty()
                        && bestPass(robot, aims, tracked, Collections.<FloorBall>emptyList(), most, b) < best) {
                    out.add(WHY_NECTAR);
                    continue;
                }
                out.add(best == Planner.OK ? WHY_NOT_BEST : best == Planner.OVER ? WHY_OVER_MAX
                        : best == Planner.BUMP ? WHY_BUMPED : WHY_UNREACHABLE);
            }
        }
        return out;
    }

    /** whyNot(): the best failure kind (Planner.OK first) of a single pass at an aim near ball b. */
    private static int bestPass(Pose robot, List<FloorBall> aims, List<FloorBall> tracked, List<FloorBall> nectar,
                                int most, FloorBall b) {
        int best = Planner.UNSAFE;
        for (FloorBall aim : aims) {
            if (Math.hypot(aim.x - b.x, aim.y - b.y) > openingHalfWidth() + MERGE_IN) {
                continue;
            }
            Planner p = new Planner(robot, Collections.singletonList(aim), tracked, nectar, most);
            p.evaluate(new int[] {1});
            // Only a pass that takes this ball (or would, but for the failure) says anything about it.
            if (p.lastFail == Planner.OK && !near(p.balls(p.lastCover), b, MERGE_IN)) {
                continue;
            }
            best = Math.min(best, p.lastFail);
        }
        return best;
    }

    private static boolean near(List<FloorBall> balls, FloorBall b, double within) {
        for (FloorBall c : balls) {
            if (Math.hypot(c.x - b.x, c.y - b.y) <= within) {
                return true;
            }
        }
        return false;
    }

    /** The curve through these aim points in this order, no checks, nothing covered, ending at the last aim. */
    public static BallCurve curve(Pose robot, List<FloorBall> aims) {
        if (aims.isEmpty()) {
            return BallCurve.EMPTY;
        }
        boolean turn = needsStartTurn(robot.heading(), aims.get(0).x - robot.x(), aims.get(0).y - robot.y());
        return build(robot, aims, turn, 1, 0, Double.POSITIVE_INFINITY, Collections.<FloorBall>emptyList());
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
        if (score == Double.POSITIVE_INFINITY) {
            return build(robot, aims, needsStartTurn(robot.heading(), aims.get(0).x - robot.x(),
                    aims.get(0).y - robot.y()), 1, 0, score, Collections.<FloorBall>emptyList());
        }
        return build(robot, aims, planner.lastTurn, planner.lastCut, planner.lastExt, score,
                planner.balls(planner.lastCover), planner.balls(planner.lastGrab));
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
        return build(robot, ordered, planner.bestTurn, planner.bestCut, planner.bestExt, planner.bestScore,
                planner.balls(planner.bestCover), planner.balls(planner.bestGrab));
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

    /**
     * A one-aim curve to this point is safe (walls, frame, centre line, radius, start turn), with the run ending as
     * it would once the aim's own balls are taken (so a ball by a wall counts if the robot can stop short of the
     * wall). Other balls are ignored here; the search checks them.
     */
    private static boolean reachable(Pose robot, FloorBall aim, List<FloorBall> wanted) {
        List<FloorBall> own = new ArrayList<>();
        for (FloorBall b : wanted) {
            if (Math.hypot(b.x - aim.x, b.y - aim.y) <= openingHalfWidth() + TINY) {
                own.add(b);
            }
        }
        return new Planner(robot, Collections.singletonList(aim), own, Integer.MAX_VALUE)
                .evaluate(new int[] {1}) < Double.POSITIVE_INFINITY;
    }

    /**
     * Blue: merged balls on our half that a one-aim curve can reach, nearest MAX_CANDIDATES. Filtered before the cut
     * so balls that can never be aimed at (in a corner, by the frame) do not crowd out ones that can.
     */
    static List<FloorBall> candidates(Pose robot, List<FloorBall> seen) {
        List<FloorBall> kept = new ArrayList<>();
        List<FloorBall> merged = merge(seen);
        for (FloorBall ball : merged) {
            if (ballOnOurHalf(Alliance.BLUE, ball.x) && reachable(robot, ball, merged)) {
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
            if (reachable(robot, aim, wanted)) {
                aims.add(aim);
            }
        }
        sortByDistance(robot, mids);
        for (FloorBall mid : mids) {
            if (aims.size() >= MAX_AIMS) {
                break;
            }
            if (reachable(robot, mid, wanted)) {
                aims.add(mid);
            }
        }
        return aims;
    }

    /** The robot must turn in place first: the first aim (dx, dy away) is more than START_TURN_DEG off heading. */
    private static boolean needsStartTurn(double heading, double dx, double dy) {
        return Math.abs(wrap(Math.atan2(dy, dx) - heading)) > Math.toRadians(START_TURN_DEG);
    }

    /**
     * The curve for this aim order: turn = start with a turn in place to face the first aim; cut = the u on the last
     * aim's Bezier where the run stops; ext = the straight run past the last aim (only with cut = 1).
     */
    private static BallCurve build(Pose robot, List<FloorBall> ordered, boolean turn, double cut, double ext,
                                   double cost, List<FloorBall> covered) {
        return build(robot, ordered, turn, cut, ext, cost, covered, Collections.<FloorBall>emptyList());
    }

    /** As above; grabbed = the covered balls taken only by a grab zone. */
    private static BallCurve build(Pose robot, List<FloorBall> ordered, boolean turn, double cut, double ext,
                                   double cost, List<FloorBall> covered, List<FloorBall> grabbed) {
        int n = ordered.size();
        if (n == 0) {
            return BallCurve.EMPTY;
        }
        boolean extended = cut >= 1 && ext > TINY;
        int size = n + 1 + (extended ? 1 : 0);
        double[] px = new double[size];
        double[] py = new double[size];
        double[] tx = new double[size];
        double[] ty = new double[size];
        px[0] = robot.x();
        py[0] = robot.y();
        for (int i = 0; i < n; i++) {
            px[i + 1] = ordered.get(i).x;
            py[i + 1] = ordered.get(i).y;
        }
        double h = robot.heading();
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
        if (extended) {
            px[n + 1] = px[n] + tx[n] * ext;
            py[n + 1] = py[n] + ty[n] * ext;
            tx[n + 1] = tx[n];
            ty[n + 1] = ty[n];
        }
        return new BallCurve(px, py, tx, ty, n, Math.min(1, cut), HANDLE, turn, h, cost, covered, grabbed);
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

    /**
     * Blue: the robot centre on our half, the footprint inside the walls (with margin) and clear of the obstacles
     * (Field.clearOfObstacles: the hive rails and the flowers, with their border; under the hive is open floor).
     */
    private static boolean fits(double x, double y, double heading) {
        if (Double.isNaN(x) || Double.isNaN(y) || Double.isNaN(heading)) {
            return false;
        }
        if (practice) {
            return true;
        }
        if (x < Field.SIZE_IN / 2) {
            return false;
        }
        // Fast path (most samples on open floor): every footprint corner is within REACH of the centre, so a centre
        // that far from the walls and from every obstacle's border fits at any heading. Otherwise check exactly.
        double lo = WALL_MARGIN_IN + REACH;
        double hi = Field.SIZE_IN - WALL_MARGIN_IN - REACH;
        if (x >= lo && x <= hi && y >= lo && y <= hi) {
            double clear = REACH + Field.OBSTACLE_BORDER_IN;
            boolean far = true;
            for (int i = 0; i < Field.OBSTACLES && far; i++) {
                far = Field.distanceToObstacle(i, x, y) > clear;
            }
            if (far) {
                return true;
            }
        }
        return footprintFits(x, y, heading);
    }

    /**
     * Field.insideWalls(x, y, heading, WALL_MARGIN_IN) && Field.clearOfObstacles(x, y, heading), without the
     * double[8] per call (this runs thousands of times a plan on the hub). Same corner arithmetic, same comparisons;
     * BallPickerTest checks they agree.
     */
    static boolean footprintFits(double x, double y, double heading) {
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);
        double lo = WALL_MARGIN_IN;
        double hi = Field.SIZE_IN - WALL_MARGIN_IN;
        for (int i = 0; i < 4; i++) {
            // Front-left, front-right, back-right, back-left, as Field.footprintCorners.
            double forward = i < 2 ? Field.ROBOT_FRONT_IN : -Field.ROBOT_BACK_IN;
            double left = i == 0 || i == 3 ? Field.ROBOT_SIDE_IN : -Field.ROBOT_SIDE_IN;
            double cx = x + forward * cos - left * sin;
            double cy = y + forward * sin + left * cos;
            if (cx < lo || cx > hi || cy < lo || cy > hi) {
                return false;
            }
        }
        return Field.clearOfObstacles(x, y, heading);
    }

    /**
     * Scores aim sequences, blue only. Point 0 is the robot, 1..m the aims. Each piece of a chain (the start turn,
     * each Bezier, the last aim's Bezier up to where the run ends) depends only on its ends and their neighbours, so
     * each is memoised with its score (+inf if unsafe), the wanted balls it sweeps into the intake (cover) and the
     * balls it pushes before taking them (hit). A chain is valid if no piece hits a ball that an earlier piece has not
     * already taken. The start choice (turn first or not) rides in the "point before" slot of the first Bezier.
     */
    private static final class Planner {
        /** Failure kinds of evaluate(), best first. */
        static final int OK = 0;
        static final int OVER = 1;
        static final int BUMP = 2;
        static final int UNSAFE = 3;

        final double[] px;
        final double[] py;
        final double heading;
        final int m;
        /** "Point before" of the first Bezier, no start turn (also: "no point after" for the last aim). */
        final int none;
        /** "Point before" of the first Bezier after a turn in place to face the first aim. */
        final int turn;
        final int k;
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
        final double[] endMemo;
        final long[] endCover;
        final long[] endHit;
        final double[] endCut;
        final double[] endExt;
        /** The end piece's grab-zone takes (part of endCover). */
        final long[] endGrab;
        /** [first aim * 2 + (turn ? 1 : 0)]. */
        final double[] startMemo;
        final long[] startCover;
        final long[] startHit;
        /** The start turn's grab-zone takes (part of startCover). */
        final long[] startGrab;
        final double[] controls = new double[8];
        final double[] p = new double[2];
        final double[] d = new double[2];
        final double[] dd = new double[2];
        final int[] near;
        private int nearCount;
        /** ballNear(): the near balls (indices into near) close to the last sample. */
        final int[] close;
        private int closeCount;
        /** Set by the piece evaluators. */
        long pieceCover;
        long pieceHit;
        long pieceGrab;
        double pieceCut;
        double pieceExt;
        /** Set by evaluate(). */
        long lastCover;
        long lastGrab;
        boolean lastTurn;
        double lastCut;
        double lastExt;
        int lastFail;

        int[] order;
        boolean[] used;
        int firstBefore;
        int[] bestOrder;
        double bestScore;
        int bestCount;
        long bestCover;
        long bestGrab;
        boolean bestTurn;
        double bestCut;
        double bestExt;
        int potential;
        /** With collect: the cheapest complete chain for each set of balls taken. */
        boolean collect;
        final Map<Long, Chain> chains = new HashMap<>();

        /** A complete chain, for stage planning. */
        static final class Chain {
            int[] order;
            long cover;
            long grab;
            int count;
            double score;
            boolean turn;
            double cut;
            double ext;
        }

        /** Nectar centres (obstacles: any pose too close to one is unsafe, see nectarClear()); nn of them. */
        final double[] nx;
        final double[] ny;
        final int nn;
        /** The footprint's front where the robot stops or turns in place (grab zone added). */
        final double grabFront;

        Planner(Pose robot, List<FloorBall> aims, List<FloorBall> tracked, int maxBalls) {
            this(robot, aims, tracked, Collections.<FloorBall>emptyList(), maxBalls);
        }

        Planner(Pose robot, List<FloorBall> aims, List<FloorBall> tracked, List<FloorBall> nectar, int maxBalls) {
            double[][] na = arrays(nectar);
            nx = na[0];
            ny = na[1];
            nn = nx.length;
            grabFront = grabFront();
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
            turn = m + 2;
            k = m + 3;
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
            close = new int[n];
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
            int k4 = k * k * k * k;
            int k3 = k * k * k;
            segMemo = new double[k4];
            segCover = new long[k4];
            segHit = new long[k4];
            endMemo = new double[k3];
            endCover = new long[k3];
            endHit = new long[k3];
            endCut = new double[k3];
            endExt = new double[k3];
            endGrab = new long[k3];
            startMemo = new double[2 * (m + 1)];
            startCover = new long[2 * (m + 1)];
            startHit = new long[2 * (m + 1)];
            startGrab = new long[2 * (m + 1)];
            Arrays.fill(segMemo, Double.NaN);
            Arrays.fill(endMemo, Double.NaN);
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

        /**
         * Score of one full aim sequence (indices 1..m), trying the start with and without a turn in place and
         * keeping the cheaper valid one; +inf if neither is valid. Sets lastCover/lastTurn/lastCut/lastExt, and
         * lastFail (the best failure kind over both starts).
         */
        double evaluate(int[] ord) {
            double best = Double.POSITIVE_INFINITY;
            int bestGrabs = Integer.MAX_VALUE;
            lastFail = UNSAFE;
            for (int v = 0; v < 2; v++) {
                int fail = OK;
                int first = v == 0 ? none : turn;
                int k0 = ord.length;
                long cover = 0;
                double total = start(ord[0], first);
                if (total == Double.POSITIVE_INFINITY) {
                    fail = UNSAFE;
                } else if ((startHit[startKey(ord[0], first)] & ~cover) != 0) {
                    fail = BUMP;
                }
                cover |= startCover[startKey(ord[0], first)];
                long grabbed = startGrab[startKey(ord[0], first)];
                for (int s = 0; s + 1 < k0 && fail == OK; s++) {
                    int before = s == 0 ? first : (s == 1 ? 0 : ord[s - 2]);
                    int from = s == 0 ? 0 : ord[s - 1];
                    int key = key(before, from, ord[s], ord[s + 1]);
                    total += segment(key, before, from, ord[s], ord[s + 1]);
                    if (total == Double.POSITIVE_INFINITY) {
                        fail = UNSAFE;
                    } else if ((segHit[key] & ~cover) != 0) {
                        fail = BUMP;
                    }
                    cover |= segCover[key];
                }
                if (fail == OK) {
                    int before = k0 == 1 ? first : (k0 == 2 ? 0 : ord[k0 - 3]);
                    int from = k0 == 1 ? 0 : ord[k0 - 2];
                    int ek = endKey(before, from, ord[k0 - 1]);
                    total += end(ek, before, from, ord[k0 - 1]);
                    if (total == Double.POSITIVE_INFINITY) {
                        fail = UNSAFE;
                    } else if ((endHit[ek] & ~cover) != 0) {
                        fail = BUMP;
                    } else {
                        grabbed |= endGrab[ek] & ~cover;
                        cover |= endCover[ek];
                        int grabs = Long.bitCount(grabbed);
                        if (Long.bitCount(cover & wanted) > maxBalls) {
                            fail = OVER;
                        } else if (grabs < bestGrabs || (grabs == bestGrabs && total < best)) {
                            best = total;
                            bestGrabs = grabs;
                            lastCover = cover;
                            lastGrab = grabbed;
                            lastTurn = first == turn;
                            lastCut = endCut[ek];
                            lastExt = endExt[ek];
                        }
                    }
                }
                lastFail = Math.min(lastFail, fail);
            }
            return best;
        }

        /**
         * The best aim sequence (most balls covered, then fewest grab-zone takes, then cheapest), or null if nothing
         * can be taken.
         */
        int[] search() {
            int most = Math.min(maxBalls, m);
            order = new int[Math.max(1, most)];
            used = new boolean[m + 1];
            bestOrder = null;
            bestScore = Double.POSITIVE_INFINITY;
            bestCount = 0;
            bestCover = 0;
            bestGrab = 0;
            potential = Math.min(maxBalls, Long.bitCount(wanted));
            search(0, 0, 0, 0);
            return bestOrder;
        }

        /**
         * order[0..depth-1] chosen. partial and cover hold the start turn and every segment already final (a
         * segment's end tangent needs the point after its end); grab the start turn's grab-zone takes. Each node is
         * also scored as a complete chain.
         */
        private void search(int depth, double partial, long cover, long grab) {
            if (depth > 0) {
                complete(depth, partial, cover, grab);
                if (depth == order.length || Long.bitCount(cover & wanted) >= maxBalls) {
                    return;
                }
            }
            for (int i = 1; i <= m; i++) {
                // Skip used aims, and aims whose balls are already taken.
                if (used[i] || (aimBalls[i] & ~cover) == 0) {
                    continue;
                }
                for (int v = 0; v < (depth == 0 ? 2 : 1); v++) {
                    double next;
                    long hit;
                    long got;
                    long nextGrab = grab;
                    if (depth == 0) {
                        firstBefore = v == 0 ? none : turn;
                        next = partial + start(i, firstBefore);
                        hit = startHit[startKey(i, firstBefore)];
                        got = startCover[startKey(i, firstBefore)];
                        nextGrab = startGrab[startKey(i, firstBefore)];
                    } else {
                        // Choosing order[depth] fixes the segment that ends at order[depth - 1].
                        int before = depth == 1 ? firstBefore : (depth == 2 ? 0 : order[depth - 3]);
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
                    // Every later piece adds a score >= 0 (the run may now end anywhere along the last aim's Bezier,
                    // so nothing more can be assumed). Only once the best already takes all it could, with no
                    // grab-zone take (fewer grabs beat a lower score), may that end the branch; ties are kept (a
                    // chain scoring the same with fewer aims still wins).
                    if (boundPruning && bestCount >= potential && bestGrab == 0 && next > bestScore + TIE_IN) {
                        continue;
                    }
                    used[i] = true;
                    order[depth] = i;
                    search(depth + 1, next, nextCover, nextGrab);
                    used[i] = false;
                }
            }
        }

        /**
         * order[0..depth-1] as a finished chain: the last aim's Bezier up to where the run ends, with the grab zone
         * there. Best: most balls (grab-zone takes included; never over maxBalls), then fewest grab-zone takes, then
         * the lowest score, then fewest aims.
         */
        private void complete(int depth, double partial, long cover, long grab) {
            int before = depth == 1 ? firstBefore : (depth == 2 ? 0 : order[depth - 3]);
            int from = depth == 1 ? 0 : order[depth - 2];
            int to = order[depth - 1];
            int ek = endKey(before, from, to);
            double total = partial + end(ek, before, from, to);
            if (total == Double.POSITIVE_INFINITY || (endHit[ek] & ~cover) != 0) {
                return;
            }
            long g = grab | (endGrab[ek] & ~cover);
            long c = cover | endCover[ek];
            int count = Long.bitCount(c & wanted);
            if (count == 0 || count > maxBalls) {
                return;
            }
            int grabs = Long.bitCount(g);
            if (collect) {
                Chain have = chains.get(c);
                int haveGrabs = have == null ? 0 : Long.bitCount(have.grab);
                if (have == null || grabs < haveGrabs || (grabs == haveGrabs && (total < have.score - TIE_IN
                        || (Math.abs(total - have.score) <= TIE_IN && depth < have.order.length)))) {
                    Chain ch = new Chain();
                    ch.order = Arrays.copyOf(order, depth);
                    ch.cover = c;
                    ch.grab = g;
                    ch.count = count;
                    ch.score = total;
                    ch.turn = firstBefore == turn;
                    ch.cut = endCut[ek];
                    ch.ext = endExt[ek];
                    chains.put(c, ch);
                }
            }
            int bestGrabs = Long.bitCount(bestGrab);
            // Equal scores (a straight run through collinear aims costs the same as one aim at its end): fewer aims.
            boolean tie = Math.abs(total - bestScore) <= TIE_IN;
            if (count > bestCount || (count == bestCount && grabs < bestGrabs)
                    || (count == bestCount && grabs == bestGrabs && !tie && total < bestScore)
                    || (count == bestCount && grabs == bestGrabs && tie && bestOrder != null
                    && depth < bestOrder.length)) {
                bestCount = count;
                bestScore = total;
                bestCover = c;
                bestGrab = g;
                bestOrder = Arrays.copyOf(order, depth);
                bestTurn = firstBefore == turn;
                bestCut = endCut[ek];
                bestExt = endExt[ek];
            }
        }

        private int key(int before, int from, int to, int after) {
            return ((before * k + from) * k + to) * k + after;
        }

        private int endKey(int before, int from, int to) {
            return (before * k + from) * k + to;
        }

        private int startKey(int first, int firstBefore) {
            return first * 2 + (firstBefore == turn ? 1 : 0);
        }

        /**
         * The start for this first aim: no turn (firstBefore = none; not allowed past START_TURN_DEG) costs nothing;
         * a turn in place to face it (firstBefore = turn; only worth it past MIN_TURN_RAD) costs TURN_COST per radian,
         * +inf if the sweep hits a wall or the frame. Its cover / hit are the balls the sweep touches.
         */
        double start(int first, int firstBefore) {
            int sk = startKey(first, firstBefore);
            double v = startMemo[sk];
            if (Double.isNaN(v)) {
                v = 0;
                pieceCover = 0;
                pieceHit = 0;
                pieceGrab = 0;
                double dx = px[first] - px[0];
                double dy = py[first] - py[0];
                double sweep = wrap(Math.atan2(dy, dx) - heading);
                if (Math.hypot(dx, dy) < TINY) {
                    v = Double.POSITIVE_INFINITY;
                } else if (firstBefore == none) {
                    if (needsStartTurn(heading, dx, dy)) {
                        v = Double.POSITIVE_INFINITY;
                    }
                } else if (Math.abs(sweep) < MIN_TURN_RAD) {
                    v = Double.POSITIVE_INFINITY;
                } else {
                    double r = REACH + Math.max(0, GRAB_AHEAD_IN);
                    collectNear(px[0] - r, px[0] + r, py[0] - r, py[0] + r);
                    // The intake runs during the turn: the grab zone at each of 3 x TURN_SAMPLES + 1 headings
                    // (about 1 deg apart for a 40 deg turn; a ball between two samples can be missed in a turn
                    // past ~120 deg, where the samples are more than 3 deg apart).
                    int steps = 3 * TURN_SAMPLES;
                    for (int s = 0; s <= steps && v == 0; s++) {
                        double h = heading + sweep * s / steps;
                        if (s % 3 == 0 && !fits(px[0], py[0], h)) {
                            v = Double.POSITIVE_INFINITY;
                        } else if (!clearOfNectar(px[0], py[0], Math.cos(h), Math.sin(h), grabFront)) {
                            // Every step (as rest() walks it), with the grab zone: the intake runs while turning.
                            v = Double.POSITIVE_INFINITY;
                        } else {
                            touch(px[0], py[0], Math.cos(h), Math.sin(h));
                            grab(px[0], py[0], Math.cos(h), Math.sin(h));
                        }
                    }
                    if (v == 0) {
                        v = TURN_COST_IN_PER_RAD * Math.abs(sweep);
                    }
                }
                startMemo[sk] = v;
                startCover[sk] = pieceCover;
                startHit[sk] = pieceHit;
                startGrab[sk] = pieceGrab;
            }
            return v;
        }

        /**
         * Tangent at point i between before and after. At the robot (i = 0): its heading if before = none (unless
         * the first aim needs a turn), straight at the first aim (after) if before = turn. At the last aim (after =
         * none): from the point before. Elsewhere: from the point before to the point after.
         */
        private boolean tangent(int before, int i, int after, double[] out) {
            double dx;
            double dy;
            if (i == 0) {
                dx = px[after] - px[0];
                dy = py[after] - py[0];
                if (before == none) {
                    if (needsStartTurn(heading, dx, dy)) {
                        return false;
                    }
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

        /** Controls of the Bezier from `from` to `to` into `controls`; false if degenerate. */
        private boolean bezierControls(int before, int from, int to, int after) {
            double[] t0 = new double[2];
            double[] t1 = new double[2];
            double chord = Math.hypot(px[to] - px[from], py[to] - py[from]);
            if (chord < TINY || !tangent(before, from, to, t0) || !tangent(from, to, after, t1)) {
                return false;
            }
            double a = HANDLE * chord;
            controls[0] = px[from];
            controls[1] = py[from];
            controls[2] = px[from] + t0[0] * a;
            controls[3] = py[from] + t0[1] * a;
            controls[4] = px[to] - t1[0] * a;
            controls[5] = py[to] - t1[1] * a;
            controls[6] = px[to];
            controls[7] = py[to];
            return true;
        }

        /** A Bezier between aims (not the last): its length + turn cost, +inf if unsafe or degenerate. Memoised. */
        double segment(int key, int before, int from, int to, int after) {
            double v = segMemo[key];
            if (Double.isNaN(v)) {
                v = Double.POSITIVE_INFINITY;
                pieceCover = 0;
                pieceHit = 0;
                if (bezierControls(before, from, to, after)) {
                    v = sample(controls);
                }
                segMemo[key] = v;
                segCover[key] = pieceCover;
                segHit[key] = pieceHit;
            }
            return v;
        }

        /**
         * The last aim's Bezier, driven until the front bumper is END_PAST_IN past the last wanted ball it takes
         * (cut part-way, or a straight extension past the aim if a ball is taken that late). With nothing taken it
         * runs to the aim. Score, cover, hit count only up to that end. Memoised by (before, from, to): the piece
         * measures its own takes, whatever earlier pieces took.
         */
        double end(int ek, int before, int from, int to) {
            double v = endMemo[ek];
            if (Double.isNaN(v)) {
                v = Double.POSITIVE_INFINITY;
                pieceCover = 0;
                pieceHit = 0;
                pieceGrab = 0;
                pieceCut = 1;
                pieceExt = 0;
                if (bezierControls(before, from, to, none)) {
                    v = sampleEnd(controls, aimBalls[to]);
                }
                endMemo[ek] = v;
                endCover[ek] = pieceCover;
                endHit[ek] = pieceHit;
                endGrab[ek] = pieceGrab;
                endCut[ek] = pieceCut;
                endExt[ek] = pieceExt;
            }
            return v;
        }

        /** No nectar too close to the robot at (x, y) facing (tx, ty), its footprint reaching frontIn ahead. */
        private boolean clearOfNectar(double x, double y, double tx, double ty, double frontIn) {
            return nn == 0 || nectarClear(x, y, tx, ty, frontIn, nx, ny, nn);
        }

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
         * Some near ball within FINE_NEAR_IN of (x, y): the next stretch is walked at the fine spacing too, for those
         * balls only (close[0..closeCount-1], indices into near[]; only they can reach the footprint before the next
         * sample).
         */
        private boolean ballNear(double x, double y) {
            closeCount = 0;
            double r2 = FINE_NEAR_IN * FINE_NEAR_IN;
            for (int n = 0; n < nearCount; n++) {
                int j = near[n];
                double dx = bx[j] - x;
                double dy = by[j] - y;
                if (dx * dx + dy * dy <= r2) {
                    close[closeCount++] = n;
                }
            }
            return closeCount > 0;
        }

        /**
         * A FINE point between two samples: only pushes count (a near ball not yet taken by this piece and in the
         * footprint but not in the intake, or a ball on the other half in the intake). Takes still come from the
         * samples alone, so the balls taken and where the run ends are as before; the fine points only reject more.
         */
        private void fineTouch(double x, double y, double tx, double ty) {
            for (int q = 0; q < closeCount; q++) {
                int j = near[close[q]];
                long bit = 1L << j;
                if ((pieceCover & bit) != 0) {
                    continue;
                }
                int c = coverage(x, y, tx, ty, bx[j], by[j]);
                if (c == HIT || (c == COVERED && (wanted & bit) == 0)) {
                    pieceHit |= bit;
                }
            }
        }

        /** fineTouch() for the end piece: a push at index s (by sample s) unless the ball is already taken. */
        private void fineRecord(int s, double x, double y, double tx, double ty, int[] takenIdx, int[] hitIdx) {
            for (int q = 0; q < closeCount; q++) {
                int n = close[q];
                if (takenIdx[n] >= 0 || hitIdx[n] >= 0) {
                    continue;
                }
                int j = near[n];
                int cov = coverage(x, y, tx, ty, bx[j], by[j]);
                if (cov == HIT || (cov == COVERED && (wanted >> j & 1) == 0)) {
                    hitIdx[n] = s;
                }
            }
        }

        /**
         * The robot at (x, y) facing (tx, ty) with the intake running and (about to be) stopped or turning in place:
         * a near ball not yet taken or pushed in its grab zone is taken too (pieceCover and pieceGrab) if wanted, or
         * pushed into the intake (pieceHit: rejected) if it is on the other half.
         */
        private void grab(double x, double y, double tx, double ty) {
            for (int n = 0; n < nearCount; n++) {
                int j = near[n];
                long bit = 1L << j;
                if (((pieceCover | pieceHit) & bit) != 0 || !inGrabZone(x, y, tx, ty, bx[j], by[j])) {
                    continue;
                }
                if ((wanted & bit) != 0) {
                    pieceCover |= bit;
                    pieceGrab |= bit;
                } else {
                    pieceHit |= bit;
                }
            }
        }

        /** The run length at which the front bumper was level with ball j (the robot at x, y facing tx, ty). */
        private double frontLevel(double run, double x, double y, double tx, double ty, int j) {
            double forward = (bx[j] - x) * tx + (by[j] - y) * ty;
            return run - (Field.ROBOT_FRONT_IN - forward);
        }

        /**
         * Walk one Bezier at most SAMPLE_IN apart: length + TURN_COST * |heading change|, +inf if any sample fails.
         * Sets pieceCover / pieceHit. Every sample lies in the control points' bounding box, so only balls within
         * REACH of that box can touch the footprint.
         */
        private double sample(double[] c) {
            collectNear(minOf(c, 0) - REACH, maxOf(c, 0) + REACH, minOf(c, 1) - REACH, maxOf(c, 1) + REACH);
            int steps = BallCurve.steps(c, SAMPLE_IN);
            double length = 0;
            double turned = 0;
            double lastX = 0;
            double lastY = 0;
            double lastH = 0;
            boolean nearPrev = false;
            for (int s = 0; s <= steps; s++) {
                if (s > 0 && nearPrev) {
                    // Fine points between the last sample and this one (a ball is close): pushes only.
                    for (int j = 1; j < FINE; j++) {
                        double fu = ((s - 1) * FINE + j) / (double) (steps * FINE);
                        BallCurve.bezier(c, fu, p);
                        BallCurve.derivative(c, fu, d);
                        double sp = Math.hypot(d[0], d[1]);
                        if (sp >= TINY) {
                            fineTouch(p[0], p[1], d[0] / sp, d[1] / sp);
                        }
                    }
                }
                double u = (double) s / steps;
                BallCurve.bezier(c, u, p);
                BallCurve.derivative(c, u, d);
                double speed = Math.hypot(d[0], d[1]);
                if (speed < TINY) {
                    return Double.POSITIVE_INFINITY;
                }
                double h = Math.atan2(d[1], d[0]);
                if (!fits(p[0], p[1], h) || tooTight(c, u)
                        || !clearOfNectar(p[0], p[1], d[0] / speed, d[1] / speed, Field.ROBOT_FRONT_IN)) {
                    return Double.POSITIVE_INFINITY;
                }
                touch(p[0], p[1], d[0] / speed, d[1] / speed);
                nearPrev = ballNear(p[0], p[1]);
                if (s > 0) {
                    length += Math.hypot(p[0] - lastX, p[1] - lastY);
                    double dh = Math.abs(wrap(h - lastH));
                    if (dh > CUSP_RAD) {
                        return Double.POSITIVE_INFINITY;
                    }
                    turned += dh;
                }
                lastX = p[0];
                lastY = p[1];
                lastH = h;
            }
            return length + TURN_COST_IN_PER_RAD * turned;
        }

        private boolean tooTight(double[] c, double u) {
            if (MIN_RADIUS_IN <= 0) {
                return false;
            }
            BallCurve.second(c, u, dd);
            return BallCurve.curvature(d, dd) * MIN_RADIUS_IN > 1;
        }

        /**
         * The last aim's Bezier: walk all of it recording, per sample, run length, turning, whether it is safe, and
         * for each near ball where it was taken (the run length at which the front bumper was level with it) or first
         * pushed. The run ends END_PAST_IN after the last take (never sooner than MIN_END_IN); past the aim it goes on
         * straight along the aim's tangent, and a ball taken on that stretch moves the end on again. Only what happens
         * before the end counts. Sets pieceCover / pieceHit / pieceCut / pieceExt.
         */
        private double sampleEnd(double[] c, long target) {
            double[] t = new double[] {c[6] - c[4], c[7] - c[5]};
            double tl = Math.hypot(t[0], t[1]);
            if (tl < TINY) {
                return Double.POSITIVE_INFINITY;
            }
            t[0] /= tl;
            t[1] /= tl;
            double ex = c[6] + t[0] * MAX_EXTENSION_IN;
            double ey = c[7] + t[1] * MAX_EXTENSION_IN;
            double r = REACH + Math.max(0, GRAB_AHEAD_IN);
            collectNear(Math.min(minOf(c, 0), ex) - r, Math.max(maxOf(c, 0), ex) + r,
                    Math.min(minOf(c, 1), ey) - r, Math.max(maxOf(c, 1), ey) + r);
            int steps = BallCurve.steps(c, SAMPLE_IN);
            double[] run = new double[steps + 1];
            double[] turnedTo = new double[steps + 1];
            int firstBad = -1;
            double[] takenAt = new double[nearCount];
            int[] takenIdx = new int[nearCount];
            int[] hitIdx = new int[nearCount];
            Arrays.fill(takenIdx, -1);
            Arrays.fill(hitIdx, -1);
            double lastX = 0;
            double lastY = 0;
            double lastH = 0;
            boolean nearPrev = false;
            for (int s = 0; s <= steps; s++) {
                if (s > 0 && nearPrev) {
                    // Fine points before sample s (a ball is close): pushes only, counted by sample s.
                    for (int j = 1; j < FINE; j++) {
                        double fu = ((s - 1) * FINE + j) / (double) (steps * FINE);
                        BallCurve.bezier(c, fu, p);
                        BallCurve.derivative(c, fu, d);
                        double sp = Math.hypot(d[0], d[1]);
                        if (sp >= TINY) {
                            fineRecord(s, p[0], p[1], d[0] / sp, d[1] / sp, takenIdx, hitIdx);
                        }
                    }
                }
                double u = (double) s / steps;
                BallCurve.bezier(c, u, p);
                BallCurve.derivative(c, u, d);
                double speed = Math.hypot(d[0], d[1]);
                double h = Math.atan2(d[1], d[0]);
                nearPrev = ballNear(p[0], p[1]);
                boolean cusp = false;
                if (s > 0) {
                    run[s] = run[s - 1] + Math.hypot(p[0] - lastX, p[1] - lastY);
                    double dh = Math.abs(wrap(h - lastH));
                    cusp = dh > CUSP_RAD;
                    turnedTo[s] = turnedTo[s - 1] + dh;
                }
                lastX = p[0];
                lastY = p[1];
                lastH = h;
                if (firstBad < 0 && (cusp || speed < TINY || !fits(p[0], p[1], h) || tooTight(c, u)
                        || !clearOfNectar(p[0], p[1], d[0] / speed, d[1] / speed, Field.ROBOT_FRONT_IN))) {
                    firstBad = s;
                }
                if (speed >= TINY) {
                    record(s, run[s], p[0], p[1], d[0] / speed, d[1] / speed, takenAt, takenIdx, hitIdx);
                }
            }
            double length = run[steps];
            double endAt = endFor(takenAt, takenIdx, length, target);
            if (endAt <= length) {
                int e = 1;
                while (e < steps && run[e] < endAt) {
                    e++;
                }
                if (firstBad >= 0 && firstBad <= e) {
                    return Double.POSITIVE_INFINITY;
                }
                double frac = run[e] > run[e - 1] ? (endAt - run[e - 1]) / (run[e] - run[e - 1]) : 1;
                pieceCut = Math.min(1, Math.max(TINY, (e - 1 + Math.max(0, Math.min(1, frac))) / steps));
                pieceExt = 0;
                BallCurve.bezier(c, pieceCut, p);
                BallCurve.derivative(c, pieceCut, d);
                double sp = Math.hypot(d[0], d[1]);
                if (sp < TINY || !clearOfNectar(p[0], p[1], d[0] / sp, d[1] / sp, grabFront)) {
                    // (The robot stops here with the intake on: no nectar in its grab zone either.)
                    return Double.POSITIVE_INFINITY;
                }
                // The stop point is one of BallCurve.samples() too: a push there counts.
                fineRecord(e, p[0], p[1], d[0] / sp, d[1] / sp, takenIdx, hitIdx);
                masks(takenIdx, hitIdx, e);
                // The robot stops here with the intake on: its grab zone is taken too.
                grab(p[0], p[1], d[0] / sp, d[1] / sp);
                return endAt + TURN_COST_IN_PER_RAD * turnedTo[e];
            }
            if (firstBad >= 0) {
                return Double.POSITIVE_INFINITY;
            }
            // Past the aim: straight on along its tangent, sample by sample, until the end (which a late take moves).
            double h = Math.atan2(t[1], t[0]);
            int s = steps;
            double ext = 0;
            while (length + ext < endAt && ext < MAX_EXTENSION_IN) {
                // Every SAMPLE_IN from the aim (the points BallCurve.samples() gives), the last one clipped.
                double grid = (Math.floor(ext / SAMPLE_IN + 1e-9) + 1) * SAMPLE_IN;
                double was = ext;
                ext = Math.min(Math.min(grid, endAt - length), MAX_EXTENSION_IN);
                double x = c[6] + t[0] * ext;
                double y = c[7] + t[1] * ext;
                if (!fits(x, y, h) || !clearOfNectar(x, y, t[0], t[1], Field.ROBOT_FRONT_IN)) {
                    return Double.POSITIVE_INFINITY;
                }
                s++;
                if (ballNear(c[6] + t[0] * was, c[7] + t[1] * was)) {
                    for (int j = 1; j < FINE; j++) {
                        double fe = was + (ext - was) * j / FINE;
                        fineRecord(s, c[6] + t[0] * fe, c[7] + t[1] * fe, t[0], t[1], takenIdx, hitIdx);
                    }
                }
                record(s, length + ext, x, y, t[0], t[1], takenAt, takenIdx, hitIdx);
                endAt = Math.max(endAt, endFor(takenAt, takenIdx, length + ext, target));
            }
            if (!clearOfNectar(c[6] + t[0] * ext, c[7] + t[1] * ext, t[0], t[1], grabFront)) {
                // The robot stops here with the intake on: no nectar in its grab zone.
                return Double.POSITIVE_INFINITY;
            }
            pieceCut = 1;
            pieceExt = ext;
            masks(takenIdx, hitIdx, s);
            grab(c[6] + t[0] * ext, c[7] + t[1] * ext, t[0], t[1]);
            return length + ext + TURN_COST_IN_PER_RAD * turnedTo[steps];
        }

        /** One pose of the end piece against the near balls: first take (and its run level) and first push. */
        private void record(int s, double runAt, double x, double y, double tx, double ty, double[] takenAt,
                            int[] takenIdx, int[] hitIdx) {
            for (int n = 0; n < nearCount; n++) {
                if (takenIdx[n] >= 0) {
                    continue;
                }
                int j = near[n];
                int cov = coverage(x, y, tx, ty, bx[j], by[j]);
                if (cov == COVERED && (wanted >> j & 1) != 0) {
                    takenIdx[n] = s;
                    takenAt[n] = frontLevel(runAt, x, y, tx, ty, j);
                } else if (cov != CLEAR && hitIdx[n] < 0) {
                    hitIdx[n] = s;
                }
            }
        }

        /** END_PAST_IN after the last take so far, at least MIN_END_IN; with no take, the whole length. */
        private double endFor(double[] takenAt, int[] takenIdx, double length, long target) {
            // The aim's own balls decide where the run ends (balls the Bezier would take after them are not reached);
            // with none of them taken, the last take of any ball.
            double last = Double.NEGATIVE_INFINITY;
            for (int n = 0; n < nearCount; n++) {
                if (takenIdx[n] >= 0 && (target >> near[n] & 1) != 0) {
                    last = Math.max(last, takenAt[n]);
                }
            }
            if (last == Double.NEGATIVE_INFINITY) {
                for (int n = 0; n < nearCount; n++) {
                    if (takenIdx[n] >= 0) {
                        last = Math.max(last, takenAt[n]);
                    }
                }
            }
            if (last == Double.NEGATIVE_INFINITY) {
                return length;
            }
            return Math.max(MIN_END_IN, last + END_PAST_IN);
        }

        private void masks(int[] takenIdx, int[] hitIdx, int upTo) {
            pieceCover = 0;
            pieceHit = 0;
            for (int n = 0; n < nearCount; n++) {
                long bit = 1L << near[n];
                if (takenIdx[n] >= 0 && takenIdx[n] <= upTo) {
                    pieceCover |= bit;
                }
                if (hitIdx[n] >= 0 && hitIdx[n] <= upTo) {
                    pieceHit |= bit;
                }
            }
        }

        private static double minOf(double[] c, int k) {
            return Math.min(Math.min(c[k], c[2 + k]), Math.min(c[4 + k], c[6 + k]));
        }

        private static double maxOf(double[] c, int k) {
            return Math.max(Math.max(c[k], c[2 + k]), Math.max(c[4 + k], c[6 + k]));
        }
    }
}
