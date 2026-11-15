package org.firstinspires.ftc.teamcode.vision;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Field;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;

/**
 * Which floor balls to take and in what order: merge repeats, keep balls on our half that the robot can reach, then
 * the shortest path through as many as possible (up to MAX_BALLS). Every leg must keep the robot centre on our half
 * and the footprint off the walls and the hive frame, including the turn at the start of the leg. Targets are robot
 * centres: INTAKE_REACH_IN - OVERSHOOT_IN short of each ball, heading along the leg (intake leading).
 */
@Configurable
public final class BallPicker {

    /** Balls closer than this are one ball. */
    public static double MERGE_IN = 3;
    /** A ball must be this far inside our half. */
    public static double HALF_MARGIN_IN = 2;
    /** Robot centre to the ball centre when the ball touches the front bumper (9.70 - 2.06). */
    public static double INTAKE_REACH_IN = 7.6;
    /** Drive this much past "touching" so the ball is taken in. */
    public static double OVERSHOOT_IN = 3;
    /** The footprint stays this far inside the walls (bumper clearance). */
    public static double WALL_MARGIN_IN = 1.0;
    /** Most balls one pickup takes. */
    public static int MAX_BALLS = 4;

    /** Only the nearest this many balls are ordered (8P4 = 1680 orders at most). */
    private static final int MAX_CANDIDATES = 8;
    private static final double SAMPLE_IN = 1;
    private static final int TURN_SAMPLES = 12;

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

    private static boolean centreOnOurHalf(Alliance alliance, double x) {
        double mid = Field.SIZE_IN / 2;
        return alliance == Alliance.BLUE ? x >= mid : x <= mid;
    }

    /** The robot-centre targets for these balls in this order, no checks (null if a ball is inside the reach). */
    public static List<Pose> targets(Pose start, List<FloorBall> ordered) {
        List<Pose> out = new ArrayList<>();
        double x = start.x();
        double y = start.y();
        // Never negative: a target past the ball would drive the robot over it the wrong way.
        double back = Math.max(0, INTAKE_REACH_IN - OVERSHOOT_IN);
        for (FloorBall ball : ordered) {
            double dx = ball.x - x;
            double dy = ball.y - y;
            double dist = Math.hypot(dx, dy);
            // Too close to turn toward and drive back: the ball must be more than the stand-off plus one sample away.
            if (dist <= back + SAMPLE_IN) {
                return null;
            }
            double heading = Math.atan2(dy, dx);
            Pose target = new Pose(ball.x - dx / dist * back, ball.y - dy / dist * back, heading);
            out.add(target);
            x = target.x();
            y = target.y();
        }
        return out;
    }

    /**
     * The robot at this ball's target (heading from the robot's start) is inside the walls and off the hive frame.
     * Run before the nearest-8 cut so balls that can never be taken do not crowd out ones that can.
     */
    private static boolean reachable(Pose start, FloorBall ball) {
        List<Pose> target = targets(start, Collections.singletonList(ball));
        if (target == null) {
            return false;
        }
        Pose p = target.get(0);
        return Field.insideWalls(p.x(), p.y(), p.heading(), WALL_MARGIN_IN)
                && Field.clearOfFrame(p.x(), p.y(), p.heading(), 0);
    }

    /** The best route (most balls, then shortest), or empty. */
    public static List<Pose> route(Pose robot, List<FloorBall> seen, Alliance alliance, int maxBalls) {
        List<FloorBall> kept = new ArrayList<>();
        for (FloorBall ball : merge(seen)) {
            if (ballOnOurHalf(alliance, ball.x) && reachable(robot, ball)) {
                kept.add(ball);
            }
        }
        final double rx = robot.x();
        final double ry = robot.y();
        Collections.sort(kept, new Comparator<FloorBall>() {
            @Override
            public int compare(FloorBall a, FloorBall b) {
                return Double.compare(Math.hypot(a.x - rx, a.y - ry), Math.hypot(b.x - rx, b.y - ry));
            }
        });
        if (kept.size() > MAX_CANDIDATES) {
            kept = new ArrayList<>(kept.subList(0, MAX_CANDIDATES));
        }
        int most = Math.min(Math.min(maxBalls, MAX_BALLS), kept.size());
        for (int count = most; count >= 1; count--) {
            Search search = new Search(robot, kept, alliance, count);
            search.run(new ArrayList<FloorBall>(), new boolean[kept.size()]);
            if (search.best != null) {
                return search.best;
            }
        }
        return new ArrayList<>();
    }

    /** Depth-first over the orders of `count` balls; prunes any partial order already longer than the best. */
    private static final class Search {
        final Pose start;
        final List<FloorBall> balls;
        final Alliance alliance;
        final int count;
        List<Pose> best;
        double bestLength = Double.POSITIVE_INFINITY;

        Search(Pose start, List<FloorBall> balls, Alliance alliance, int count) {
            this.start = start;
            this.balls = balls;
            this.alliance = alliance;
            this.count = count;
        }

        void run(List<FloorBall> order, boolean[] used) {
            List<Pose> targets = targets(start, order);
            if (targets == null) {
                return;
            }
            double length = length(targets);
            if (length >= bestLength || !lastLegClear(targets)) {
                return;
            }
            if (order.size() == count) {
                best = targets;
                bestLength = length;
                return;
            }
            for (int i = 0; i < balls.size(); i++) {
                if (!used[i]) {
                    used[i] = true;
                    order.add(balls.get(i));
                    run(order, used);
                    order.remove(order.size() - 1);
                    used[i] = false;
                }
            }
        }

        double length(List<Pose> targets) {
            double total = 0;
            double x = start.x();
            double y = start.y();
            for (Pose p : targets) {
                total += Math.hypot(p.x() - x, p.y() - y);
                x = p.x();
                y = p.y();
            }
            return total;
        }

        /** The newest leg (earlier legs were checked when they were added): the turn at its start, then the drive. */
        boolean lastLegClear(List<Pose> targets) {
            if (targets.isEmpty()) {
                return true;
            }
            int n = targets.size();
            Pose from = n == 1 ? start : targets.get(n - 2);
            Pose to = targets.get(n - 1);
            double sweep = Math.atan2(Math.sin(to.heading() - from.heading()), Math.cos(to.heading() - from.heading()));
            for (int s = 0; s <= TURN_SAMPLES; s++) {
                double h = from.heading() + sweep * s / TURN_SAMPLES;
                if (!fits(from.x(), from.y(), h)) {
                    return false;
                }
            }
            double dist = Math.hypot(to.x() - from.x(), to.y() - from.y());
            int steps = Math.max(1, (int) Math.ceil(dist / SAMPLE_IN));
            for (int s = 0; s <= steps; s++) {
                double t = (double) s / steps;
                if (!fits(from.x() + (to.x() - from.x()) * t, from.y() + (to.y() - from.y()) * t, to.heading())) {
                    return false;
                }
            }
            return true;
        }

        boolean fits(double x, double y, double heading) {
            return centreOnOurHalf(alliance, x) && Field.insideWalls(x, y, heading, WALL_MARGIN_IN)
                    && Field.clearOfFrame(x, y, heading, 0);
        }
    }
}
