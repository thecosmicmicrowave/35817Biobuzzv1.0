package org.firstinspires.ftc.teamcode.commands;

import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.pedro.LimitedMecanum;
import org.firstinspires.ftc.teamcode.util.MathUtil;
import org.firstinspires.ftc.teamcode.vision.BallCurve;
import org.firstinspires.ftc.teamcode.vision.BallFinder;
import org.firstinspires.ftc.teamcode.vision.BallPlan;
import org.firstinspires.ftc.teamcode.vision.FloorBall;
import org.firstinspires.ftc.teamcode.vision.LimelightBallFinder;
import org.firstinspires.ftc.teamcode.vision.PoseHistory;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * One FloorCommands.pickUp run, from the moment the robot has stopped (see pickUp for the behaviour).
 * <p>
 * The camera watch runs the whole time: a command alongside everything else records the robot pose into a
 * PoseHistory and polls the watch once per loop (one camera read, never blocking), so frames from the sweep and the
 * drive are placed with the pose at their capture time. Planning happens in one loop, as before; re-plan checks only
 * plan when something new was seen, at most every REPLAN_MIN_MS.
 */
final class FloorPickup {

    private final Robot robot;
    private final int maxBalls;
    private final Alliance alliance;
    private final Pose home;
    private final long startNs;
    private final PoseHistory history = new PoseHistory();
    private final BallFinder.Watch watch;
    private final FloorScan scan;
    private final Replanner replanner;
    private final boolean[] gaveUp = {false};
    /** The sweep's hold heading, radians. */
    private double setpoint;
    private boolean driving;
    /** The pickup held short of a nectar (the intake stops at once, without AFTER_MS). */
    private boolean nectarHold;

    FloorPickup(Robot robot, int maxBalls) {
        this.robot = robot;
        this.maxBalls = maxBalls;
        alliance = robot.alliance();
        home = robot.pose();
        startNs = System.nanoTime();
        history.record(startNs, home);
        BallFinder.Watch w;
        try {
            w = robot.balls().watch(history);
        } catch (RuntimeException e) {
            w = BallFinder.missing("the camera watch did not start: " + e).watch(history);
        }
        watch = w;
        scan = new FloorScan(home);
        setpoint = home.heading();
        replanner = new Replanner(alliance, maxBalls);
    }

    /** The whole pickup, with the pose recorder and camera poll alongside. */
    Command command() {
        return deadline(flow(), Command.build().setExecute(this::tick).setDone(() -> false));
    }

    /** Every loop: record the pose, read the camera once, and while driving note the balls now in the intake. */
    private void tick() {
        Pose pose = robot.pose();
        history.record(System.nanoTime(), pose);
        try {
            watch.poll();
        } catch (RuntimeException e) {
            // A failed read adds nothing; the next loop tries again.
        }
        if (driving) {
            replanner.markTaken(pose, balls());
        }
    }

    private List<FloorBall> balls() {
        try {
            return watch.balls();
        } catch (RuntimeException e) {
            return Collections.emptyList();
        }
    }

    /** The nectar the watch has seen (obstacles the plan keeps clear of). */
    private List<FloorBall> nectar() {
        try {
            return watch.nectar();
        } catch (RuntimeException e) {
            return Collections.emptyList();
        }
    }

    private Command flow() {
        if (watch.blind()) {
            return Commands.lazy(() -> planAndDrive(robot.pose()));
        }
        return Commands.waitUntil(this::firstLookDone).then(Commands.lazy(this::sweepOn));
    }

    /** The stationary first look: LimelightBallFinder.FRAMES frames accepted, or LOOK_TIMEOUT_MS gone. */
    private boolean firstLookDone() {
        return watch.frames() >= Math.max(1, LimelightBallFinder.FRAMES)
                || (System.nanoTime() - startNs) / 1e6 >= LimelightBallFinder.LOOK_TIMEOUT_MS;
    }

    private boolean enough() {
        return scan.enough(alliance, maxBalls, balls());
    }

    /**
     * The next sweep leg (raced with "enough balls seen"), or the end of the sweep: not turned = plan here; stopped
     * early = hold the sweep heading where it is and plan from there; both sides done = sweep back to the start
     * heading, then plan.
     */
    private Command sweepOn() {
        double next = FloorCommands.SCAN_ENABLED ? scan.next(alliance, maxBalls, balls(), nectar()) : Double.NaN;
        if (!Double.isNaN(next)) {
            return ramp(next).raceWith(Commands.waitUntil(this::enough)).then(Commands.lazy(this::sweepOn));
        }
        if (!scan.turned()) {
            return Commands.lazy(() -> planAndDrive(robot.pose()));
        }
        // Both sides done, or stopped early: back to the start heading (as before), then plan from there. The way back
        // only crosses headings already looked at, so it is the plain (fast) turn: its frames may be dropped as
        // blurred, nothing is lost. AutoCommands.turnTo ends within TURN_DONE_DEG of it (or TURN_CAP_MS).
        return Commands.lazy(() -> {
            setpoint = home.heading();
            return AutoCommands.turnTo(robot, home);
        }).then(Commands.lazy(() -> {
            Pose live = robot.pose();
            return planAndDrive(new Pose(live.x(), live.y(), home.heading()));
        }));
    }

    /**
     * Turn in place at the start position to target, the hold heading moving at most SWEEP_MAX_DEG_S (the follower has
     * no turn-rate limit of its own). Done once the hold heading is there; the robot trails it a little and the next
     * leg carries on from the hold heading without a stop.
     */
    private Command ramp(final double target) {
        final double[] from = {0};
        final long[] began = {0};
        return Command.build()
                .setStart(() -> {
                    from[0] = setpoint;
                    began[0] = System.nanoTime();
                })
                .setExecute(() -> {
                    setpoint = MathUtil.wrapRadians(FloorCommands.rampHeading(from[0], target,
                            (System.nanoTime() - began[0]) / 1e9, FloorCommands.SWEEP_MAX_DEG_S));
                    robot.follower().hold(new Pose(home.x(), home.y(), setpoint));
                })
                .setDone(() -> Math.abs(MathUtil.wrapRadians(setpoint - target)) < 1e-9);
    }

    /** Plan from start with every ball seen, then drive it (re-planning on the way); nothing to take = done. */
    private Command planAndDrive(Pose start) {
        List<FloorBall> seen = balls();
        List<FloorBall> nectar = nectar();
        BallPlan plan = FloorCommands.plan(start, seen, nectar, 1 + scan.sides(), alliance, maxBalls);
        // Short of the balls wanted (a rail or a flower in the way)? Plan from a detour point around it instead.
        FloorCommands.Detour detour = FloorCommands.detour(start, seen, nectar, alliance, maxBalls, plan);
        Command lead = Commands.instant(() -> { });
        if (detour != null) {
            plan = FloorCommands.plan(detour.end, seen, nectar, 1 + scan.sides(), alliance, maxBalls);
            FloorCommands.logDetour(start, detour);
            double h = detour.end.heading();
            lead = AutoCommands.turnTo(robot, new Pose(start.x(), start.y(), h))
                    .then(AutoCommands.drive(robot, FloorCommands.legsPath(start.x(), start.y(), detour.legs, h)));
        }
        FloorCommands.recordWatch(watch.lines());
        replanner.start(plan, seen, nectar, nowMs());
        if (plan.isEmpty()) {
            return Commands.instant(() -> { });
        }
        // Held short of a nectar: stop the rollers at once (no AFTER_MS), they could pull it in.
        return lead.then(Commands.instant(() -> driving = true))
                .then(deadline(sequential(Commands.lazy(this::stages), Commands.lazy(() -> nectarHold
                                ? Commands.instant(() -> { }) : Commands.waitMs(FloorCommands.AFTER_MS))),
                        robot.intake.intake()))
                .then(robot.intake.stopIntake())
                .then(Commands.instant(() -> {
                    LimitedMecanum.maxPower = 1;
                    driving = false;
                    FloorCommands.recordWatch(watch.lines());
                }));
    }

    /**
     * The current plan's stages (FloorCommands.stage each: turn in place if any, curve, hold; stuck = give up the
     * rest), raced with the re-plan check. A switch to a new plan cancels the stage being driven and starts the new
     * plan's stages from the live pose (built here, when it happens).
     */
    private Command stages() {
        BallPlan plan = replanner.plan();
        if (plan.isEmpty() || gaveUp[0]) {
            return Commands.instant(() -> { });
        }
        List<Command> steps = new ArrayList<>();
        List<BallCurve> list = plan.stages();
        for (int i = 0; i < list.size(); i++) {
            final BallCurve stage = list.get(i);
            if (i > 0) {
                steps.add(Commands.instant(replanner::boundary));
            }
            steps.add(Commands.lazy(() -> gaveUp[0] ? Commands.instant(() -> { })
                    : FloorCommands.stage(robot, stage, gaveUp)));
        }
        final boolean[] switched = {false};
        final boolean[] held = {false};
        // Checked in execute, not done(): Ivy asks done() more than once a loop.
        Command check = Command.build()
                .setExecute(() -> {
                    if (switched[0] || held[0] || gaveUp[0]) {
                        return;
                    }
                    long t0 = System.nanoTime();
                    List<FloorBall> seen = balls();
                    List<FloorBall> nectar = nectar();
                    BallPlan next = replanner.check(robot.pose(), seen, nectar, nowMs());
                    if (next != null) {
                        switched[0] = true;
                        FloorCommands.recordReplan(next, replanner.allCovered(), seen, nectar, replanner.replans(),
                                (System.nanoTime() - t0) / 1e6);
                        FloorCommands.recordWatch(watch.lines());
                    } else if (replanner.held()) {
                        // The rest would take extras, push a ball or come too close to a nectar and no valid plan is
                        // left: stop here, short of them (the race cancels the stage).
                        held[0] = true;
                        gaveUp[0] = true;
                        nectarHold = replanner.safetyReason().startsWith(Replanner.NECTAR);
                        FloorCommands.recordNectar(nectar);
                    } else if (nectar.size() != FloorCommands.lastNectar().size()) {
                        // A nectar seen (or lost) with no switch: shown on the field all the same.
                        FloorCommands.recordNectar(nectar);
                    }
                    FloorCommands.recordSafety(replanner.safetyReplans(),
                            replanner.safetyReason() + (held[0] ? " -> held" : ""));
                })
                .setDone(() -> switched[0] || held[0]);
        return sequential(steps.toArray(new Command[0])).raceWith(check)
                .then(Commands.lazy(() -> {
                    if (held[0]) {
                        // Cancelling the stage does not stop Pedro: hold the live pose ourselves.
                        return Commands.instant(() -> {
                            LimitedMecanum.maxPower = 1;
                            robot.follower().hold(robot.pose());
                        });
                    }
                    return switched[0] ? stages() : Commands.instant(() -> { });
                }));
    }

    private static long nowMs() {
        return System.nanoTime() / 1_000_000L;
    }
}
