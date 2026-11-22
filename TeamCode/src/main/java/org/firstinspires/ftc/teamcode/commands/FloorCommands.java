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

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.field.Alliance;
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
    /** Before planning, turn in place this far each way and look again if the start heading did not show enough. */
    public static boolean SCAN_ENABLED = true;
    /** Scan turn each way, degrees. */
    public static double SCAN_DEG = 30;
    /** Balls from different looks closer than this are the same ball (two balls are at least 2.8 in apart). */
    public static double SCAN_MERGE_IN = 4;
    /** ...and turning slower than this (deg/s): a look while still rotating places balls at the wrong angle. */
    public static double STOP_TURN_DEG_S = 5;
    /** After each scan turn has settled, wait this long more before the look (the camera's frames catch up). */
    public static double SETTLE_MS = 150;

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

    private FloorCommands() {
    }

    /**
     * Wait until the robot is nearly stopped and look. If that shows fewer than maxBalls balls on our half (and
     * SCAN_ENABLED), turn in place SCAN_DEG left, settle and look, then SCAN_DEG right, settle and look (a side whose
     * turn is unsafe is skipped; the scan stops once maxBalls are seen), then turn back to the start heading and
     * settle (see FloorScan). Then plan from the live pose with every ball seen, and drive one curve that sweeps the
     * chosen balls into the intake (through a few aim points; a column ahead is one pass), intake leading, turning in
     * place first only when the first aim is far off the robot's heading. Built step by step as it runs: no pollen
     * seen on our half (or no camera) = ends after the looks.
     * <p>
     * maxBalls must be the hopper capacity still free: nothing here counts the balls already held.
     * <p>
     * The whole chain is one path. If the robot gets stuck (AutoCommands.driveIntakingUnjam: slower than
     * STUCK_SPEED_IN_PER_S for STUCK_MS, e.g. jammed on a ball), it gives up the WHOLE remaining chain, holds where it
     * is and pickUp ends: the balls after the stuck point are not driven to and nothing re-plans. Re-run pickUp from
     * the live pose if more balls are wanted.
     * <p>
     * The robot ends near the curve's run-past end (or wherever it gave up), not at a known pose. Whatever runs after
     * pickUp must start from the live pose: build its path lazily (see {@link #driveFromHere}), never ahead of time,
     * or Pedro cuts a straight line from wherever the robot ended, possibly across the hive frame.
     */
    public static Command pickUp(Robot robot, int maxBalls) {
        return waitStopped(robot).then(Commands.lazy(() -> {
            FloorScan scan = new FloorScan(robot.pose());
            scan.look(robot.pose(), robot.balls());
            return scanOn(robot, scan, maxBalls);
        }));
    }

    /**
     * The rest of the scan from here (see FloorScan): turn in place to the next side, settle, look, repeat; then turn
     * back to the start heading if the scan turned, settle, and plan from the live pose with every ball seen.
     */
    private static Command scanOn(Robot robot, FloorScan scan, int maxBalls) {
        double next = SCAN_ENABLED ? scan.next(robot.alliance(), maxBalls) : Double.NaN;
        if (Double.isNaN(next)) {
            Command planAndDrive = Commands.lazy(() -> drive(robot, plan(robot.pose(), scan, robot.alliance(),
                    maxBalls)));
            if (!scan.turned()) {
                return planAndDrive;
            }
            return AutoCommands.turnTo(robot, scan.home()).then(waitStopped(robot)).then(planAndDrive);
        }
        Pose home = scan.home();
        return AutoCommands.turnTo(robot, new Pose(home.x(), home.y(), next))
                .then(waitStopped(robot))
                .then(Commands.waitMs(SETTLE_MS))
                .then(Commands.lazy(() -> {
                    scan.look(robot.pose(), robot.balls());
                    return scanOn(robot, scan, maxBalls);
                }));
    }

    /** A line from the live pose to target (built when it starts), driven and held there. */
    public static Command driveFromHere(Robot robot, Pose target) {
        return Commands.lazy(() -> {
            Pose from = robot.pose();
            return AutoCommands.drive(robot, Paths.line(from, target).linear(from, target));
        });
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
        List<FloorBall> seen = scan.balls();
        BallPlan curve = BallPlan.EMPTY;
        long planStart = System.nanoTime();
        try {
            BallPlan planned = BallPicker.plan(start, seen, alliance, maxBalls);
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
            reasons = BallPicker.whyNot(start, seen, alliance, maxBalls, curve.covered());
        } catch (RuntimeException e) {
            reasons = Collections.emptyList();
        }
        lastSeen = seen;
        lastReasons = reasons;
        lastScanLooks = scan.looks();
        lastRoute = curve.aims();
        lastStages = curve.stages();
        lastCovered = curve.covered();
        lastPathPoints = curve.samples();
        lastPlanMs = planMs;
        return curve;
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

    /** One stage: its turn in place if any, then its curve with the stuck check; holds at the end (or where stuck). */
    private static Command stage(Robot robot, BallCurve curve, boolean[] gaveUp) {
        final Path path = path(curve);
        final long[] lastMoveMs = {0};
        List<Command> steps = new ArrayList<>();
        if (curve.startTurn()) {
            steps.add(AutoCommands.turnTo(robot, curve.start()));
        }
        steps.add(Commands.instant(() -> {
            LimitedMecanum.maxPower = MathUtil.clamp(PICKUP_PCT / 100.0, 0, 1);
            lastMoveMs[0] = System.currentTimeMillis();
        }));
        steps.add(follow(robot.follower(), path).raceWith(Commands.waitUntil(() -> {
            Velocity v = robot.velocity();
            long now = System.currentTimeMillis();
            if (Math.hypot(v.vx, v.vy) > AutoCommands.STUCK_SPEED_IN_PER_S) {
                lastMoveMs[0] = now;
            }
            gaveUp[0] = now - lastMoveMs[0] >= AutoCommands.STUCK_MS;
            return gaveUp[0];
        })));
        steps.add(Commands.instant(() -> {
            LimitedMecanum.maxPower = 1;
            robot.follower().hold(gaveUp[0] ? robot.pose() : path.endPose());
        }));
        return sequential(steps.toArray(new Command[0]));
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
