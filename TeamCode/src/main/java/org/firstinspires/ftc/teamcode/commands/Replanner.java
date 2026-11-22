package org.firstinspires.ftc.teamcode.commands;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.vision.BallPicker;
import org.firstinspires.ftc.teamcode.vision.BallPlan;
import org.firstinspires.ftc.teamcode.vision.BallTracker;
import org.firstinspires.ftc.teamcode.vision.FloorBall;

import java.util.ArrayList;
import java.util.List;

/**
 * Re-planning a floor pickup while it drives (no robot, no clock: the caller passes the live pose, the balls seen
 * and the time).
 * <ul>
 * <li>Taken: a ball (planned or seen) whose centre is in the intake opening at the live pose (BallPicker.coverage =
 *     COVERED) is taken from then on. Conservative and simple: anything that went through the intake counts against
 *     the hopper, planned or not, and a ball within BallTracker.MATCH_IN of a taken one is that ball.</li>
 * <li>check() runs at most every FloorCommands.REPLAN_MIN_MS, or at once after a stage ended (boundary()), and at
 *     most FloorCommands.MAX_REPLANS plans are switched to per pickup.</li>
 * <li>It plans only if something changed since the last plan or check: a ball not within FloorCommands.SCAN_MERGE_IN
 *     of any ball known then, or a planned ball (not yet taken) that moved more than FloorCommands.REPLAN_SHIFT_IN.</li>
 * <li>The new plan is from the live pose over the balls not taken, for the hopper room left (maxBalls - taken). It
 *     replaces the rest of the current plan only if it takes MORE balls than the current plan still will.</li>
 * </ul>
 */
final class Replanner {

    private final Alliance alliance;
    private final int maxBalls;
    private BallPlan plan = BallPlan.EMPTY;
    private List<FloorBall> known = new ArrayList<>();
    private final List<FloorBall> taken = new ArrayList<>();
    private long lastCheckMs;
    private boolean boundary;
    private int replans;

    Replanner(Alliance alliance, int maxBalls) {
        this.alliance = alliance;
        this.maxBalls = maxBalls;
    }

    /** The first plan, made at nowMs from these balls. */
    void start(BallPlan first, List<FloorBall> seen, long nowMs) {
        plan = first == null ? BallPlan.EMPTY : first;
        known = new ArrayList<>(seen);
        lastCheckMs = nowMs;
    }

    /** A stage just ended: the next check may run at once. */
    void boundary() {
        boundary = true;
    }

    /** Marks every planned or seen ball now in the intake opening at the live pose as taken. */
    void markTaken(Pose live, List<FloorBall> seen) {
        double tx = Math.cos(live.heading());
        double ty = Math.sin(live.heading());
        List<FloorBall> candidates = new ArrayList<>(plan.covered());
        candidates.addAll(seen);
        for (FloorBall b : candidates) {
            if (!isTaken(b) && BallPicker.coverage(live.x(), live.y(), tx, ty, b.x, b.y) == BallPicker.COVERED) {
                taken.add(b);
            }
        }
    }

    private boolean isTaken(FloorBall b) {
        return near(taken, b, BallTracker.MATCH_IN) >= 0;
    }

    /** Index of the ball in list nearest b within radius, or -1. */
    private static int near(List<FloorBall> list, FloorBall b, double radius) {
        int best = -1;
        double bestD = radius;
        for (int i = 0; i < list.size(); i++) {
            double d = Math.hypot(list.get(i).x - b.x, list.get(i).y - b.y);
            if (d < bestD) {
                bestD = d;
                best = i;
            }
        }
        return best;
    }

    /** The plan to switch to now (it is then the current plan), or null to keep driving the current one. */
    BallPlan check(Pose live, List<FloorBall> seen, long nowMs) {
        if (replans >= FloorCommands.MAX_REPLANS) {
            return null;
        }
        if (!boundary && nowMs - lastCheckMs < FloorCommands.REPLAN_MIN_MS) {
            return null;
        }
        boundary = false;
        lastCheckMs = nowMs;
        List<FloorBall> left = new ArrayList<>();
        for (FloorBall b : seen) {
            if (!isTaken(b)) {
                left.add(b);
            }
        }
        if (!changed(left)) {
            return null;
        }
        known = left;
        int room = maxBalls - taken.size();
        int still = remaining();
        if (room <= still) {
            return null;
        }
        BallPlan next;
        try {
            next = BallPicker.plan(live, left, alliance, room);
        } catch (RuntimeException e) {
            return null;
        }
        if (next == null || next.covered().size() <= still) {
            return null;
        }
        plan = next;
        replans++;
        return next;
    }

    /** A ball unlike any known at the last plan or check, or a planned ball that moved. */
    private boolean changed(List<FloorBall> left) {
        for (FloorBall b : left) {
            if (near(known, b, FloorCommands.SCAN_MERGE_IN) < 0) {
                return true;
            }
        }
        for (FloorBall p : plan.covered()) {
            if (isTaken(p)) {
                continue;
            }
            int i = near(left, p, FloorCommands.SCAN_MERGE_IN);
            if (i >= 0 && Math.hypot(left.get(i).x - p.x, left.get(i).y - p.y) > FloorCommands.REPLAN_SHIFT_IN) {
                return true;
            }
        }
        return false;
    }

    int replans() {
        return replans;
    }

    /** The plan being driven (the first, or the last one switched to). */
    BallPlan plan() {
        return plan;
    }

    List<FloorBall> taken() {
        return taken;
    }

    /** Balls the current plan takes that are not taken yet. */
    int remaining() {
        int n = 0;
        for (FloorBall b : plan.covered()) {
            if (!isTaken(b)) {
                n++;
            }
        }
        return n;
    }

    /** Every ball this pickup takes: the ones taken before the current plan, then the current plan's. */
    List<FloorBall> allCovered() {
        List<FloorBall> all = new ArrayList<>();
        for (FloorBall t : taken) {
            if (near(plan.covered(), t, BallTracker.MATCH_IN) < 0) {
                all.add(t);
            }
        }
        all.addAll(plan.covered());
        return all;
    }
}
