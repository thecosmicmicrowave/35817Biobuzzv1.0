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
import org.firstinspires.ftc.teamcode.vision.BallFinder;
import org.firstinspires.ftc.teamcode.vision.BallPicker;
import org.firstinspires.ftc.teamcode.vision.FloorBall;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/** Auto floor pickup: look once, plan the route through up to maxBalls pollen on our half, drive it intaking. */
@Configurable
public final class FloorCommands {

    /** Drive power cap while picking up, percent. */
    public static double PICKUP_PCT = 50;
    /** Keep intaking this long after the last ball. */
    public static double AFTER_MS = 250;
    /** Looks only start once the robot is slower than this (in/s)... */
    public static double STOP_SPEED_IN_S = 1.0;
    /** ...or after waiting this long. */
    public static double STOP_WAIT_MS = 400;

    private static List<FloorBall> lastSeen = Collections.emptyList();
    private static List<Pose> lastRoute = Collections.emptyList();

    private FloorCommands() {
    }

    /**
     * Wait until the robot is nearly stopped, look, plan and drive the route, each leg turning in place first.
     * Built when it starts: no pollen seen on our half (or no camera) = ends at once.
     * <p>
     * maxBalls must be the hopper capacity still free: nothing here counts the balls already held.
     * <p>
     * The robot ends wherever the last leg stopped (or gave up), not at a known pose. Whatever runs after pickUp must
     * start from the live pose: build its path lazily (see {@link #driveFromHere}), never ahead of time, or Pedro
     * cuts a straight line from wherever the robot ended, possibly across the hive frame.
     */
    public static Command pickUp(Robot robot, int maxBalls) {
        return waitStopped(robot).then(Commands.lazy(() -> {
            Pose start = robot.pose();
            List<Pose> route = plan(start, robot.balls(), robot.alliance(), maxBalls);
            return drive(robot, start, route);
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

    /** Look and route; any failure (camera, null, planner) is an empty route so the auto carries on. */
    static List<Pose> plan(Pose start, BallFinder finder, Alliance alliance, int maxBalls) {
        List<FloorBall> seen = Collections.emptyList();
        List<Pose> route = Collections.emptyList();
        try {
            List<FloorBall> looked = finder.look(start);
            if (looked != null) {
                seen = looked;
                List<Pose> planned = BallPicker.route(start, seen, alliance, maxBalls);
                if (planned != null) {
                    route = planned;
                }
            }
        } catch (RuntimeException e) {
            route = Collections.emptyList();
        }
        lastSeen = seen;
        lastRoute = route;
        return route;
    }

    /**
     * Per leg: turn in place to the leg's heading at its start point, one intaking drive, then AFTER_MS more intake
     * so each ball gets dwell time. An empty route is a command that ends at once.
     */
    static Command drive(Robot robot, Pose start, List<Pose> route) {
        if (route.isEmpty()) {
            return Commands.instant(() -> { });
        }
        List<Command> steps = new ArrayList<>();
        List<Path> legs = legs(start, route);
        Pose from = start;
        for (int i = 0; i < legs.size(); i++) {
            Pose to = route.get(i);
            steps.add(AutoCommands.turnTo(robot, new Pose(from.x(), from.y(), to.heading())));
            steps.add(AutoCommands.driveIntakingUnjam(robot, legs.get(i), PICKUP_PCT));
            steps.add(AutoCommands.intakeFor(robot, AFTER_MS));
            from = to;
        }
        return sequential(steps.toArray(new Command[0]));
    }

    /** Straight legs from the robot through each target, facing along the leg (intake leading). */
    public static List<Path> legs(Pose start, List<Pose> route) {
        List<Path> legs = new ArrayList<>();
        Pose from = start;
        for (Pose to : route) {
            legs.add(Paths.line(from, to).tangent());
            from = to;
        }
        return legs;
    }

    /** The balls the last pickUp saw (telemetry). */
    public static List<FloorBall> lastSeen() {
        return lastSeen;
    }

    /** The route the last pickUp planned (telemetry). */
    public static List<Pose> lastRoute() {
        return lastRoute;
    }
}
