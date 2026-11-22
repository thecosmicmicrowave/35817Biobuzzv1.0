package org.firstinspires.ftc.teamcode.commands;

import static com.pedropathing.ivy.groups.Groups.sequential;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.vision.BallCurve;
import org.firstinspires.ftc.teamcode.vision.BallFinder;
import org.firstinspires.ftc.teamcode.vision.BallPicker;
import org.firstinspires.ftc.teamcode.vision.FloorBall;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * Auto floor pickup: look once, plan one smooth curve through up to maxBalls pollen on our half (BallPicker), drive
 * it intaking without stopping.
 */
@Configurable
public final class FloorCommands {

    /** Drive power cap while picking up, percent. */
    public static double PICKUP_PCT = 50;
    /** Keep intaking this long after the run past the last ball. */
    public static double AFTER_MS = 250;
    /** Looks only start once the robot is slower than this (in/s)... */
    public static double STOP_SPEED_IN_S = 1.0;
    /** ...or after waiting this long. */
    public static double STOP_WAIT_MS = 400;

    private static List<FloorBall> lastSeen = Collections.emptyList();
    private static List<Pose> lastRoute = Collections.emptyList();
    private static List<FloorBall> lastCovered = Collections.emptyList();
    private static List<Pose> lastPathPoints = Collections.emptyList();
    private static double lastPlanMs = 0;

    private FloorCommands() {
    }

    /**
     * Wait until the robot is nearly stopped, look, plan and drive one curve that sweeps the chosen balls into the
     * intake (through a few aim points: ball centres or side-by-side pair midpoints; a column ahead is one pass),
     * intake leading, turning in place first only when the first aim is far off the robot's heading.
     * Built when it starts: no pollen seen on our half (or no camera) = ends at once.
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
            Pose start = robot.pose();
            BallCurve curve = plan(start, robot.balls(), robot.alliance(), maxBalls);
            return drive(robot, curve);
        }));
    }

    /** A line from the live pose to target (built when it starts), driven and held there. */
    public static Command driveFromHere(Robot robot, Pose target) {
        return Commands.lazy(() -> {
            Pose from = robot.pose();
            return AutoCommands.drive(robot, Paths.line(from, target).linear(from, target));
        });
    }

    /** Done once the speed is under STOP_SPEED_IN_S, or after STOP_WAIT_MS, whichever comes first. */
    static Command waitStopped(Robot robot) {
        return Commands.waitUntil(() -> {
            Velocity v = robot.velocity();
            return Math.hypot(v.vx, v.vy) < STOP_SPEED_IN_S;
        }).raceWith(Commands.waitMs(STOP_WAIT_MS));
    }

    /** Look and plan; any failure (camera, null, planner) is an empty curve so the auto carries on. */
    static BallCurve plan(Pose start, BallFinder finder, Alliance alliance, int maxBalls) {
        List<FloorBall> seen = Collections.emptyList();
        BallCurve curve = BallCurve.EMPTY;
        long planStart = System.nanoTime();
        try {
            List<FloorBall> looked = finder.look(start);
            planStart = System.nanoTime();
            if (looked != null) {
                seen = looked;
                BallCurve planned = BallPicker.route(start, seen, alliance, maxBalls);
                if (planned != null) {
                    curve = planned;
                }
            }
        } catch (RuntimeException e) {
            curve = BallCurve.EMPTY;
        }
        lastSeen = seen;
        lastRoute = curve.aims();
        lastCovered = curve.covered();
        lastPathPoints = curve.samples();
        lastPlanMs = (System.nanoTime() - planStart) / 1e6;
        return curve;
    }

    /**
     * Turn in place first if the curve asks for it, one intaking drive along the whole curve, then AFTER_MS more
     * intake. An empty curve is a command that ends at once.
     */
    static Command drive(Robot robot, BallCurve curve) {
        if (curve.isEmpty()) {
            return Commands.instant(() -> { });
        }
        List<Command> steps = new ArrayList<>();
        if (curve.startTurn()) {
            steps.add(AutoCommands.turnTo(robot, curve.start()));
        }
        steps.add(AutoCommands.driveIntakingUnjam(robot, path(curve), PICKUP_PCT));
        steps.add(AutoCommands.intakeFor(robot, AFTER_MS));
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

    /** The balls the last pickUp's curve sweeps into the intake (telemetry). */
    public static List<FloorBall> lastCovered() {
        return lastCovered;
    }

    /** Points along the curve the last pickUp planned, about BallPicker.SAMPLE_IN apart (for drawing). */
    public static List<Pose> lastPathPoints() {
        return lastPathPoints;
    }
}
