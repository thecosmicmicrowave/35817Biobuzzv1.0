package org.firstinspires.ftc.teamcode.commands;

import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.field.Navigator;
import org.firstinspires.ftc.teamcode.pedro.LimitedMecanum;
import org.firstinspires.ftc.teamcode.util.MathUtil;
import org.firstinspires.ftc.teamcode.vision.BallCurve;
import org.firstinspires.ftc.teamcode.vision.BallFinder;
import org.firstinspires.ftc.teamcode.vision.BallPicker;
import org.firstinspires.ftc.teamcode.vision.BallPlan;
import org.firstinspires.ftc.teamcode.vision.FloorBall;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * Auto floor pickup: look (scanning left and right if needed), plan up to maxBalls pollen on our half (BallPicker:
 * one smooth curve, or a few stages when one curve cannot take them all), drive it intaking without a break.
 */
@Configurable
public final class FloorCommands {

    /** Drive power cap while picking up, percent. */
    public static double PICKUP_PCT = 85;
    /** Keep intaking this long after the run past the last ball. */
    public static double AFTER_MS = 250;
    /** Looks only start once the robot is slower than this (in/s)... */
    public static double STOP_SPEED_IN_S = 1.0;
    /** ...or after waiting this long. */
    public static double STOP_WAIT_MS = 400;
    /** Before planning, sweep in place this far each way, looking all the time, if the start heading showed too few. */
    public static boolean SCAN_ENABLED = true;
    /** Scan sweep to the left (counterclockwise), degrees. 2026-12-03: 25 (was 30 each way). */
    public static double SCAN_LEFT_DEG = 25;
    /** Scan sweep to the right (clockwise), degrees. 2026-12-03: 45 (was 30 each way). */
    public static double SCAN_RIGHT_DEG = 45;
    /**
     * Balls from different blocking looks closer than this are the same ball (FloorScan.look); while re-planning, a
     * ball farther than this from every ball known at the last plan is a new ball.
     */
    public static double SCAN_MERGE_IN = 4;
    /** ...and turning slower than this (deg/s) before the first look. */
    public static double STOP_TURN_DEG_S = 5;
    /**
     * Sweep turn rate cap, deg/s. Pedro 3.0.2's follower has no turn-rate limit (only translational constraints), so
     * the sweep moves its hold heading at this rate each loop. Kept under BallTracker.MAX_LOOK_TURN_DEG_S so the
     * sweep's frames are not dropped as blurred.
     */
    public static double SWEEP_MAX_DEG_S = 75;
    /** While driving, look for a better plan at most this often (and at each stage end), ms. */
    public static double REPLAN_MIN_MS = 500;
    /** Most plan switches per pickup. */
    public static int MAX_REPLANS = 2;
    /**
     * Most SAFETY plan switches per pickup (their own cap: MAX_REPLANS never blocks one). A safety re-plan comes when
     * the rest of the plan, judged against the balls seen now, would take more than the hopper room or push a ball.
     */
    public static int MAX_SAFETY_REPLANS = 2;
    /** A planned ball whose seen position moved more than this (inches) also asks for a re-plan check. */
    public static double REPLAN_SHIFT_IN = 2;

    /** The heading (radians) moving from `from` toward `to` the short way at rateDegS for elapsedS, stopping at `to`. */
    static double rampHeading(double from, double to, double elapsedS, double rateDegS) {
        double d = MathUtil.wrapRadians(to - from);
        double step = Math.toRadians(rateDegS) * Math.max(0, elapsedS);
        return Math.abs(d) <= step ? from + d : from + Math.signum(d) * step;
    }

    /** Slower than STOP_SPEED_IN_S and turning slower than STOP_TURN_DEG_S. */
    static boolean stopped(Velocity v) {
        return Math.hypot(v.vx, v.vy) < STOP_SPEED_IN_S && Math.abs(v.omega) < Math.toRadians(STOP_TURN_DEG_S);
    }

    /** For each ball in lastSeen(), why the plan does not take it ("" if it does; BallPicker.WHY_*). */
    public static List<String> lastReasons() {
        return lastReasons;
    }

    private static List<FloorBall> lastSeen = Collections.emptyList();
    private static List<Pose> lastRoute = Collections.emptyList();
    private static List<BallCurve> lastStages = Collections.emptyList();
    private static List<FloorBall> lastCovered = Collections.emptyList();
    private static List<Pose> lastPathPoints = Collections.emptyList();
    private static double lastPlanMs = 0;
    private static int lastScanLooks = 0;
    private static List<String> lastReasons = Collections.emptyList();
    private static int lastReplans = 0;
    private static int lastSafetyReplans = 0;
    private static String lastSafetyReason = "";
    private static List<String> lastWatchLines = Collections.emptyList();
    private static List<FloorBall> lastNectar = Collections.emptyList();
    private static String lastNectarNote = "";

    private FloorCommands() {
    }

    /** The nectar the last plan or re-plan kept clear of (for drawing). */
    public static List<FloorBall> lastNectar() {
        return lastNectar;
    }

    /**
     * Telemetry: "" with no nectar seen, else how many and whether they kept balls out of the plan ("2 nectar seen:
     * it keeps 1 ball(s) out of the plan").
     */
    public static String lastNectarNote() {
        return lastNectarNote;
    }

    /**
     * Wait until the robot is nearly stopped, then look the whole time (FloorPickup): every camera frame is placed with
     * the robot pose at its capture time (a pose history recorded every loop) and fused in field inches. The first
     * look is the stationary one (LimelightBallFinder.FRAMES frames or LOOK_TIMEOUT_MS). If it shows fewer than
     * maxBalls on our half (and SCAN_ENABLED), sweep in place without stopping, looking all the way: to SCAN_LEFT_DEG left,
     * then to SCAN_RIGHT_DEG right, at most SWEEP_MAX_DEG_S (a side whose turn is unsafe is skipped), then a plain turn back
     * to the start heading. The sweep stops as soon as maxBalls are seen (then turns straight back). Then plan from the
     * live position at the start heading with every ball seen and drive it (one curve, or a few stages), intake
     * running throughout, still looking: a ball seen only now (or a planned ball
     * that moved) may switch to a new plan from the live pose (see Replanner: at most every REPLAN_MIN_MS or at a
     * stage end, at most MAX_REPLANS, only if it takes more balls; balls already taken count against maxBalls). If the
     * rest of the plan would now take more than the room left or push a ball, a SAFETY re-plan (own cap
     * MAX_SAFETY_REPLANS) switches to a valid plan within the room, or, with none, holds and ends the pickup. Never
     * more than maxBalls.
     * No pollen seen on our half (or no camera) = ends after the looks.
     * <p>
     * maxBalls must be the hopper capacity still free: nothing here counts the balls already held.
     * <p>
     * If the robot gets stuck in a stage (slower than AutoCommands.STUCK_SPEED_IN_PER_S for STUCK_MS, e.g. jammed on a
     * ball), it gives up the WHOLE remaining plan, holds where it is and pickUp ends (no re-plan after that).
     * <p>
     * The robot ends near the curve's run-past end (or wherever it gave up), not at a known pose. Whatever runs after
     * pickUp must start from the live pose: build its path lazily (see {@link #driveFromHere}), never ahead of time,
     * or Pedro cuts a straight line from wherever the robot ended, possibly across the hive frame.
     */
    public static Command pickUp(Robot robot, int maxBalls) {
        return waitStopped(robot).then(Commands.lazy(() -> new FloorPickup(robot, maxBalls).command()));
    }

    /** A line from the live pose to target (built when it starts), driven and held there. */
    public static Command driveFromHere(Robot robot, Pose target) {
        return Commands.lazy(() -> {
            Pose from = robot.pose();
            return AutoCommands.drive(robot, Paths.line(from, target).linear(from, target));
        });
    }

    /**
     * From the live pose (built when it starts) to target, around the hive rails and the flowers (Navigator: straight
     * legs at one heading, under the hive allowed, our half only). Turns in place to the target heading first if that
     * turn is clear, else drives at the current heading and turns at the end. With no route either way: the old
     * straight line (driveFromHere).
     */
    public static Command driveAround(Robot robot, Pose target) {
        return Commands.lazy(() -> {
            Pose from = robot.pose();
            Around a = around(from, target, robot.alliance());
            if (a == null) {
                return AutoCommands.drive(robot, Paths.line(from, target).linear(from, target));
            }
            Command before = a.before.isEmpty() ? Commands.instant(() -> { })
                    : AutoCommands.drive(robot, legsPath(from.x(), from.y(), a.before, from.heading()));
            Command after = a.after.isEmpty() ? Commands.instant(() -> { })
                    : AutoCommands.drive(robot, legsPath(a.turn[0], a.turn[1], a.after, target.heading()));
            return before.then(AutoCommands.turnTo(robot, new Pose(a.turn[0], a.turn[1], target.heading())))
                    .then(after);
        });
    }

    /** Grid step for the turn points driveAround tries when it cannot turn at either end, inches. */
    public static double TURN_GRID_IN = 4;

    /**
     * driveAround's plan: legs at the heading it has (before) to a turn point, the turn there to target's heading,
     * then legs at that heading (after) to the target. Either list may be empty.
     */
    static final class Around {
        final List<double[]> before;
        final double[] turn;
        final List<double[]> after;

        Around(List<double[]> before, double[] turn, List<double[]> after) {
            this.before = before;
            this.turn = turn;
            this.after = after;
        }
    }

    /**
     * From from to target around the rails and flowers (Navigator), the robot turning once, in place, where the turn is
     * clear: at the start if it can, else at the target, else at the grid point (TURN_GRID_IN) on our half giving the
     * shortest drive. Null if there is none.
     */
    static Around around(Pose from, Pose target, Alliance alliance) {
        double fh = from.heading();
        double th = target.heading();
        List<double[]> none = Collections.emptyList();
        double[] start = {from.x(), from.y()};
        if (BallPicker.turnClear(from.x(), from.y(), fh, th)) {
            List<double[]> legs = Navigator.route(from.x(), from.y(), target.x(), target.y(), th, alliance);
            if (legs != null) {
                return new Around(new ArrayList<>(none), start, legs);
            }
        }
        double[] end = {target.x(), target.y()};
        if (BallPicker.turnClear(target.x(), target.y(), fh, th)) {
            List<double[]> legs = Navigator.route(from.x(), from.y(), target.x(), target.y(), fh, alliance);
            if (legs != null) {
                return new Around(legs, end, new ArrayList<>(none));
            }
        }
        // Turn points: a grid over our half, nearest the straight drive first; stop once even a straight drive
        // through the point is longer than the best route found.
        List<double[]> points = new ArrayList<>();
        double step = Math.max(1, TURN_GRID_IN);
        double s = Field.SIZE_IN;
        for (double x = step; x < s; x += step) {
            if (!BallPicker.ballOnOurHalf(alliance, x)) {
                continue;
            }
            for (double y = step; y < s; y += step) {
                double bound = Math.hypot(x - from.x(), y - from.y()) + Math.hypot(target.x() - x, target.y() - y);
                points.add(new double[] {x, y, bound});
            }
        }
        Collections.sort(points, (p, q) -> Double.compare(p[2], q[2]));
        Around best = null;
        double bestLength = Double.MAX_VALUE;
        for (double[] p : points) {
            if (p[2] >= bestLength) {
                break;
            }
            if (!BallPicker.turnClear(p[0], p[1], fh, th)) {
                continue;
            }
            List<double[]> before = Navigator.route(from.x(), from.y(), p[0], p[1], fh, alliance);
            if (before == null) {
                continue;
            }
            List<double[]> after = Navigator.route(p[0], p[1], target.x(), target.y(), th, alliance);
            if (after == null) {
                continue;
            }
            double length = Navigator.length(from.x(), from.y(), before) + Navigator.length(p[0], p[1], after);
            if (length < bestLength) {
                bestLength = length;
                best = new Around(before, new double[] {p[0], p[1]}, after);
            }
        }
        return best;
    }

    /** Straight legs from (x, y) through the waypoints, all at one heading, as one Pedro path. */
    public static Path legsPath(double x, double y, List<double[]> waypoints, double heading) {
        Path[] paths = new Path[waypoints.size()];
        Pose prev = new Pose(x, y, heading);
        for (int i = 0; i < paths.length; i++) {
            Pose next = new Pose(waypoints.get(i)[0], waypoints.get(i)[1], heading);
            paths[i] = Paths.line(prev, next).constant(next);
            prev = next;
        }
        return Paths.path(paths);
    }

    /** Plan from a detour point when the plan from here takes fewer balls than wanted. Off = never detour. */
    public static boolean DETOURS = true;
    /** Detour points tried (the obstacle corners nearest the balls), each a full plan: keep it small on the hub. */
    public static int DETOUR_CANDIDATES = 6;
    /** Half-size of the box around each ball the detour drive keeps out of (the intake is off then), inches. */
    public static double DETOUR_BALL_CLEAR_IN = 3.5;

    /** One logcat line (tag FloorPickup) for a detour taken. */
    static void logDetour(Pose start, Detour detour) {
        StringBuilder sb = new StringBuilder(String.format(Locale.US, "detour from (%.1f, %.1f) facing %.0f:",
                start.x(), start.y(), Math.toDegrees(detour.end.heading())));
        for (double[] p : detour.legs) {
            sb.append(String.format(Locale.US, " (%.1f, %.1f)", p[0], p[1]));
        }
        sb.append(String.format(Locale.US, ", then takes %d", detour.plan.covered().size()));
        RobotLog.ii("FloorPickup", sb.toString());
    }

    /** A turn in place to end's heading, a drive at that heading to a detour point, then the plan from there. */
    static final class Detour {
        final List<double[]> legs;
        final Pose end;
        final BallPlan plan;

        Detour(List<double[]> legs, Pose end, BallPlan plan) {
            this.legs = legs;
            this.end = end;
            this.plan = plan;
        }
    }

    /**
     * If the plan from start takes fewer than the balls wanted (seen on our half, at most maxBalls): the best plan from
     * one of the DETOUR_CANDIDATES obstacle corners nearest the balls, if it takes more balls; else null. Ties go to
     * the shorter detour. The robot first turns in place (where that turn is clear) to the start heading or a field
     * axis, then drives at that heading around the obstacles (and the balls) to the corner, so it can arrive already
     * facing along a rail: under the hive there is no room to turn round.
     */
    static Detour detour(Pose start, List<FloorBall> seen, List<FloorBall> nectar, Alliance alliance, int maxBalls,
                         BallPlan direct) {
        if (!DETOURS || BallPicker.practice) {
            return null;
        }
        List<FloorBall> ours = new ArrayList<>();
        double cx = 0;
        double cy = 0;
        for (FloorBall b : seen) {
            if (BallPicker.ballOnOurHalf(alliance, b.x)) {
                ours.add(b);
                cx += b.x;
                cy += b.y;
            }
        }
        int wanted = Math.min(maxBalls, ours.size());
        int best = direct.covered().size();
        if (ours.isEmpty() || best >= wanted) {
            return null;
        }
        final double mx = cx / ours.size();
        final double my = cy / ours.size();
        List<double[]> boxes = new ArrayList<>();
        double r = DETOUR_BALL_CLEAR_IN;
        for (FloorBall b : seen) {
            boxes.add(new double[] {b.x - r, b.x + r, b.y - r, b.y + r});
        }
        for (FloorBall b : nectar) {
            boxes.add(new double[] {b.x - r, b.x + r, b.y - r, b.y + r});
        }
        // Candidates {x, y, heading}: the corners at each heading the robot can turn to here.
        List<double[]> candidates = new ArrayList<>();
        double[] headings = {start.heading(), 0, Math.PI / 2, Math.PI, 3 * Math.PI / 2};
        for (int i = 0; i < headings.length; i++) {
            double h = headings[i];
            if (i > 0 && Math.abs(MathUtil.wrapRadians(h - start.heading())) < Math.toRadians(1)) {
                continue;
            }
            if (i > 0 && !BallPicker.turnClear(start.x(), start.y(), start.heading(), h)) {
                continue;
            }
            for (double[] c : Navigator.corners(h, alliance, start.x())) {
                candidates.add(new double[] {c[0], c[1], h});
            }
        }
        Collections.sort(candidates, (p, q) -> Double.compare(Math.hypot(p[0] - mx, p[1] - my),
                Math.hypot(q[0] - mx, q[1] - my)));
        Detour chosen = null;
        double chosenLength = Double.MAX_VALUE;
        int tried = 0;
        for (double[] c : candidates) {
            if (tried >= DETOUR_CANDIDATES) {
                break;
            }
            List<double[]> legs = Navigator.route(start.x(), start.y(), c[0], c[1], c[2], alliance, boxes);
            if (legs == null) {
                continue;
            }
            tried++;
            Pose end = new Pose(c[0], c[1], c[2]);
            BallPlan plan;
            try {
                plan = BallPicker.plan(end, seen, nectar, alliance, maxBalls);
            } catch (RuntimeException e) {
                continue;
            }
            if (plan == null) {
                continue;
            }
            int taken = plan.covered().size();
            double length = Navigator.length(start.x(), start.y(), legs);
            if (taken > best || (chosen != null && taken == best && length < chosenLength)) {
                best = taken;
                chosen = new Detour(legs, end, plan);
                chosenLength = length;
            }
        }
        return chosen;
    }

    /** Done once stopped() (moving and turning), or after STOP_WAIT_MS, whichever comes first. */
    static Command waitStopped(Robot robot) {
        return Commands.waitUntil(() -> stopped(robot.velocity())).raceWith(Commands.waitMs(STOP_WAIT_MS));
    }

    /** One look from start, then plan; any failure (camera, null, planner) is an empty plan. */
    static BallPlan plan(Pose start, BallFinder finder, Alliance alliance, int maxBalls) {
        FloorScan scan = new FloorScan(start);
        scan.look(start, finder);
        return plan(start, scan, alliance, maxBalls);
    }

    /**
     * Plan from start with every ball the scan saw; a planner failure is an empty curve so the auto carries on.
     * Records the telemetry (lastSeen = the merged balls, lastScanLooks, ...).
     */
    static BallPlan plan(Pose start, FloorScan scan, Alliance alliance, int maxBalls) {
        return plan(start, scan.balls(), scan.looks(), alliance, maxBalls);
    }

    /**
     * Plan from start over these balls (seen in `looks` looks); a planner failure is an empty curve so the auto
     * carries on. Records the telemetry (lastSeen, lastScanLooks, ...; lastReplans back to 0).
     */
    static BallPlan plan(Pose start, List<FloorBall> seen, int looks, Alliance alliance, int maxBalls) {
        return plan(start, seen, Collections.<FloorBall>emptyList(), looks, alliance, maxBalls);
    }

    /**
     * As above, staying clear of this nectar (BallPicker: obstacles only, never taken). Also records lastNectar and
     * lastNectarNote (how many seen balls only the nectar keeps the plan from).
     */
    static BallPlan plan(Pose start, List<FloorBall> seen, List<FloorBall> nectar, int looks, Alliance alliance,
                         int maxBalls) {
        BallPlan curve = BallPlan.EMPTY;
        long planStart = System.nanoTime();
        try {
            BallPlan planned = BallPicker.plan(start, seen, nectar, alliance, maxBalls);
            if (planned != null) {
                curve = planned;
            }
        } catch (RuntimeException e) {
            curve = BallPlan.EMPTY;
        }
        // The plan's own time (route + the drawing samples); the telemetry reasons below are not part of it.
        curve.samples();
        double planMs = (System.nanoTime() - planStart) / 1e6;
        List<String> reasons = Collections.emptyList();
        try {
            reasons = BallPicker.whyNot(start, seen, nectar, alliance, maxBalls, curve.covered());
        } catch (RuntimeException e) {
            reasons = Collections.emptyList();
        }
        int blocked = 0;
        for (String r : reasons) {
            if (BallPicker.WHY_NECTAR.equals(r)) {
                blocked++;
            }
        }
        lastNectar = nectar;
        lastNectarNote = nectar.isEmpty() ? "" : String.format(Locale.US, "%d nectar seen%s", nectar.size(),
                blocked > 0 ? String.format(Locale.US, ": it keeps %d ball(s) out of the plan", blocked)
                        : ", plan keeps clear");
        lastSeen = seen;
        lastReasons = reasons;
        lastScanLooks = looks;
        lastRoute = curve.aims();
        lastStages = curve.stages();
        lastCovered = curve.covered();
        lastPathPoints = curve.samples();
        lastPlanMs = planMs;
        lastReplans = 0;
        lastSafetyReplans = 0;
        lastSafetyReason = "";
        logPlan(start, seen, nectar, reasons, looks, curve);
        return curve;
    }

    /** One logcat line per plan (tag FloorPickup): what was seen, why each ball was left, what the plan takes. */
    private static void logPlan(Pose start, List<FloorBall> seen, List<FloorBall> nectar, List<String> reasons,
                                int looks, BallPlan curve) {
        try {
            StringBuilder sb = new StringBuilder();
            sb.append(String.format(Locale.US, "plan from (%.1f, %.1f, %.0f deg), %d look(s): %d seen, %d nectar, takes %d;",
                    start.x(), start.y(), Math.toDegrees(start.heading()), looks, seen.size(), nectar.size(),
                    curve.covered().size()));
            for (int i = 0; i < seen.size(); i++) {
                FloorBall b = seen.get(i);
                String why = i < reasons.size() && reasons.get(i) != null && !reasons.get(i).isEmpty()
                        ? reasons.get(i) : "-";
                sb.append(String.format(Locale.US, " (%.1f, %.1f) %s;", b.x, b.y, why));
            }
            for (FloorBall n : nectar) {
                sb.append(String.format(Locale.US, " nectar (%.1f, %.1f);", n.x, n.y));
            }
            RobotLog.ii("FloorPickup", sb.toString());
        } catch (RuntimeException e) {
            // Logging never stops the pickup.
        }
    }

    /**
     * Records a plan switched to while driving: lastStages / lastRoute / lastPathPoints are the new plan's (what is
     * driven from now on), lastCovered every ball the pickup takes (taken before the switch, then the new plan's),
     * lastSeen the balls seen now (no why-not reasons: not worked out while driving), lastNectar the nectar seen now.
     */
    static void recordReplan(BallPlan plan, List<FloorBall> allCovered, List<FloorBall> seen, List<FloorBall> nectar,
                             int replans, double planMs) {
        lastNectar = nectar;
        lastNectarNote = nectar.isEmpty() ? "" : String.format(Locale.US, "%d nectar seen, re-plan keeps clear",
                nectar.size());
        plan.samples();
        lastSeen = seen;
        lastReasons = Collections.emptyList();
        lastRoute = plan.aims();
        lastStages = plan.stages();
        lastCovered = allCovered;
        lastPathPoints = plan.samples();
        lastPlanMs = planMs;
        lastReplans = replans;
    }

    /**
     * Records the safety side of a re-plan check (Fix 9): safety re-plans so far, and why the last one (or a hold)
     * came: "nectar" (the rest would come too close to a nectar), "extras" (the rest would take more than the room
     * left), "bump", with " -> held" when the pickup stopped
     * where it was because no valid plan was left.
     */
    static void recordSafety(int safetyReplans, String reason) {
        lastSafetyReplans = safetyReplans;
        lastSafetyReason = reason;
    }

    /** Safety re-plans while the last pickUp drove (the rest of its plan took extras or pushed a ball). */
    public static int lastSafetyReplans() {
        return lastSafetyReplans;
    }

    /** Why the last safety re-plan or hold came ("extras", "bump", "... -> held"), or "" if none. */
    public static String lastSafetyReason() {
        return lastSafetyReason;
    }

    /**
     * Records nectar seen while driving with no plan switch (a hold, or a nectar off the route): lastNectar for the
     * drawing, and the note says how many were seen. The caller records only when it changed.
     */
    static void recordNectar(List<FloorBall> nectar) {
        lastNectar = nectar;
        lastNectarNote = nectar.isEmpty() ? "" : String.format(Locale.US, "%d nectar seen while driving",
                nectar.size());
    }

    /** Records the pickup's camera telemetry lines (the watch's summary, skip counts and balls). */
    static void recordWatch(List<String> lines) {
        lastWatchLines = lines;
    }

    /** Plans switched to while the last pickUp drove. */
    public static int lastReplans() {
        return lastReplans;
    }

    /** The last pickUp's camera lines: frames, skips (blurred, before the look, ...), one line per ball. */
    public static List<String> lastWatchLines() {
        return lastWatchLines;
    }

    /**
     * One command for the whole pickup. The intake runs the whole time, without a break: through every stage (its
     * turn in place if it has one, then its curve at PICKUP_PCT) and AFTER_MS more once the robot holds at the end.
     * Stuck in a stage (slower than AutoCommands.STUCK_SPEED_IN_PER_S for AutoCommands.STUCK_MS) = stop that path,
     * hold where it is, and skip the stages after it (no re-plan: the balls they wanted are left). An empty plan is a
     * command that ends at once.
     */
    static Command drive(Robot robot, BallPlan plan) {
        if (plan.isEmpty()) {
            return Commands.instant(() -> { });
        }
        final boolean[] gaveUp = {false};
        List<Command> steps = new ArrayList<>();
        for (final BallCurve stage : plan.stages()) {
            steps.add(Commands.lazy(() -> gaveUp[0] ? Commands.instant(() -> { }) : stage(robot, stage, gaveUp)));
        }
        steps.add(Commands.waitMs(AFTER_MS));
        return deadline(sequential(steps.toArray(new Command[0])), robot.intake.intake())
                .then(robot.intake.stopIntake())
                .then(Commands.instant(() -> LimitedMecanum.maxPower = 1));
    }

    /**
     * One stage: its back-up if any (a straight Pedro line backward from the live pose to where the back-up ends,
     * heading held at the stage's start heading, at PICKUP_PCT, with the stuck check), its turn in place if any, then
     * its curve with the stuck check; holds at the end (or where stuck). Stuck in the back-up skips the rest.
     */
    static Command stage(Robot robot, BallCurve curve, boolean[] gaveUp) {
        final Path path = path(curve);
        final long[] lastMoveMs = {0};
        List<Command> steps = new ArrayList<>();
        if (curve.backup() > 0) {
            steps.add(Commands.instant(() -> {
                LimitedMecanum.maxPower = MathUtil.clamp(PICKUP_PCT / 100.0, 0, 1);
                lastMoveMs[0] = System.currentTimeMillis();
            }));
            steps.add(Commands.lazy(() -> follow(robot.follower(), backupPath(robot.pose(), curve))
                    .raceWith(stuck(robot, lastMoveMs, gaveUp))));
            // The turn in place runs as it does without a back-up (full power).
            steps.add(Commands.instant(() -> LimitedMecanum.maxPower = 1));
        }
        if (curve.startTurn()) {
            steps.add(Commands.lazy(() -> gaveUp[0] ? Commands.instant(() -> { })
                    : AutoCommands.turnTo(robot, curve.start())));
        }
        steps.add(Commands.instant(() -> {
            LimitedMecanum.maxPower = MathUtil.clamp(PICKUP_PCT / 100.0, 0, 1);
            lastMoveMs[0] = System.currentTimeMillis();
        }));
        steps.add(Commands.lazy(() -> gaveUp[0] ? Commands.instant(() -> { })
                : follow(robot.follower(), path).raceWith(stuck(robot, lastMoveMs, gaveUp))));
        steps.add(Commands.instant(() -> {
            LimitedMecanum.maxPower = 1;
            robot.follower().hold(gaveUp[0] ? robot.pose() : path.endPose());
        }));
        return sequential(steps.toArray(new Command[0]));
    }

    /**
     * Done (and gaveUp set) once the robot has been slower than AutoCommands.STUCK_SPEED_IN_PER_S for
     * AutoCommands.STUCK_MS since lastMoveMs.
     */
    private static Command stuck(Robot robot, long[] lastMoveMs, boolean[] gaveUp) {
        return Commands.waitUntil(() -> {
            Velocity v = robot.velocity();
            long now = System.currentTimeMillis();
            if (Math.hypot(v.vx, v.vy) > AutoCommands.STUCK_SPEED_IN_PER_S) {
                lastMoveMs[0] = now;
            }
            gaveUp[0] = now - lastMoveMs[0] >= AutoCommands.STUCK_MS;
            return gaveUp[0];
        });
    }

    /**
     * The stage's back-up as a Pedro line from `from` (the live pose) to where the back-up ends, heading held at the
     * stage's start heading (robotHeading): the robot drives backward, intake still facing forward.
     */
    public static Path backupPath(Pose from, BallCurve curve) {
        Pose to = curve.backupEnd();
        return Paths.line(new Pose(from.x(), from.y(), to.heading()), to).constant(to);
    }

    /**
     * One line per stage for telemetry: "1: 2 ball(s)", "2: back 6 in, turn 35 deg, 2 ball(s)" (Fix 10: back-ups
     * shown).
     */
    public static List<String> stageLines(List<BallCurve> stages) {
        List<String> out = new ArrayList<>();
        for (int i = 0; i < stages.size(); i++) {
            BallCurve c = stages.get(i);
            StringBuilder sb = new StringBuilder().append(i + 1).append(": ");
            if (c.backup() > 0) {
                sb.append(String.format(Locale.US, "back %.0f in, ", c.backup()));
            }
            if (c.startTurn()) {
                sb.append(String.format(Locale.US, "turn %.0f deg, ",
                        Math.toDegrees(MathUtil.wrapRadians(c.start().heading() - c.robotHeading()))));
            }
            sb.append(c.covered().size()).append(" ball(s)");
            out.add(sb.toString());
        }
        return out;
    }

    /** The curve as one Pedro compound path of cubic Beziers, heading along the tangent (intake leading). */
    public static Path path(BallCurve curve) {
        Path[] parts = new Path[curve.segmentCount()];
        for (int seg = 0; seg < parts.length; seg++) {
            double[] c = curve.controls(seg);
            parts[seg] = Paths.curve(new Pose(c[0], c[1]), new Pose(c[2], c[3]), new Pose(c[4], c[5]),
                    new Pose(c[6], c[7]));
        }
        return Paths.path(parts).tangent();
    }

    /** How many looks the last pickUp took before planning (1 = no scan turns). */
    public static int lastScanLooks() {
        return lastScanLooks;
    }

    /** How long the last plan took, ms: BallPicker.route + the drawing samples, not the camera look (telemetry). */
    public static double lastPlanMs() {
        return lastPlanMs;
    }

    /** The balls the last pickUp saw (telemetry). */
    public static List<FloorBall> lastSeen() {
        return lastSeen;
    }

    /**
     * The aim points the last pickUp planned to drive over (ball centres or side-by-side pair midpoints), in order,
     * with the curve's heading there.
     */
    public static List<Pose> lastRoute() {
        return lastRoute;
    }

    /** Every stage of the last pickUp's plan, in order (one curve each; stage k starts where k-1 ended). */
    public static List<BallCurve> lastStages() {
        return lastStages;
    }

    /** The balls the last pickUp's plan sweeps into the intake, all stages (telemetry). */
    public static List<FloorBall> lastCovered() {
        return lastCovered;
    }

    /** Points along the curve the last pickUp planned, about BallPicker.SAMPLE_IN apart (for drawing). */
    public static List<Pose> lastPathPoints() {
        return lastPathPoints;
    }
}
