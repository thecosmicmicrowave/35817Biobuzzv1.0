package org.firstinspires.ftc.teamcode.commands;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.vision.BallCurve;
import org.firstinspires.ftc.teamcode.vision.BallPicker;
import org.firstinspires.ftc.teamcode.vision.BallPlan;
import org.firstinspires.ftc.teamcode.vision.BallTracker;
import org.firstinspires.ftc.teamcode.vision.FloorBall;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/**
 * Re-planning a floor pickup while it drives (no robot, no clock: the caller passes the live pose, the balls seen
 * and the time).
 * <ul>
 * <li>Taken: a ball (planned or seen) whose centre is in the intake opening at the live pose (BallPicker.coverage =
 *     COVERED) is taken from then on. Conservative and simple: anything that went through the intake counts against
 *     the hopper, planned or not, and a ball within BallTracker.MATCH_IN of a taken one is that ball.</li>
 * <li>check() runs at most every FloorCommands.REPLAN_MIN_MS, or at once after a stage ended (boundary()).</li>
 * <li>It looks only if something changed since the last plan or check: a ball left over after matching each ball
 *     known then to at most one ball now within FloorCommands.SCAN_MERGE_IN (so one far "ball" that splits into a
 *     touching cluster up close is a change), or a planned ball (not yet taken) that moved more than
 *     FloorCommands.REPLAN_SHIFT_IN.</li>
 * <li>SAFETY (Fix 9): the rest of the current plan, from where the robot is along it, is judged against the balls
 *     seen now with the planner's rules (BallPicker.rest). If it would take more than the hopper room left (extras:
 *     never allowed, holding more than maxBalls is over-possession) or push a ball (bump), it plans again from the
 *     live pose within the room and switches to that plan, however few it takes. If there is no valid plan, it HOLDS
 *     at once: the pickup ends where the robot is (held()), short of the extra balls (stopping with fewer is right).
 *     At most FloorCommands.MAX_SAFETY_REPLANS safety switches; past that cap it holds. MAX_REPLANS never blocks a
 *     safety re-plan.</li>
 * <li>NECTAR: the nectar seen now is passed in too (never taken, never left out). A nectar new since the last plan or
 *     check, or one that moved more than REPLAN_SHIFT_IN, is a change and checks at once. If the rest of the plan
 *     would come within the nectar clearance of any nectar (BallPicker.rest: Rest.nectar), that is a safety re-plan
 *     (reason NECTAR, first among the reasons) to a plan clear of all of it, or a hold.</li>
 * <li>Otherwise (the rest is allowed) the old rule: plan from the live pose for the room left and switch only if it
 *     takes more, at most FloorCommands.MAX_REPLANS switches.</li>
 * <li>Balls inside the footprint at the live pose are left out of both (the robot is already over them; with them
 *     in, every plan from the live pose would be rejected). Then the new plan may not start with a back-up (Fix 10:
 *     backing away would uncover such a ball, uncounted); otherwise a re-plan may even back up before its stage 1
 *     (over the floor just driven; the initial plan never does).</li>
 * <li>Back-ups (Fix 10): while a stage's back-up is under way the progress along it stays at its start (the curve's
 *     first samples are near the robot as it backs, but are still ahead); once the robot has been within
 *     BACKUP_DONE_IN of where the back-up ends, the back-up is done and the safety check leaves it out.</li>
 * </ul>
 */
final class Replanner {

    /** safetyReason(): the rest would take more than the hopper room. */
    static final String EXTRAS = "extras";
    /** safetyReason(): the rest would push a ball. */
    static final String BUMP = "bump";
    /** safetyReason(): the rest would come within the nectar clearance of a nectar (BallPicker.nectarClear). */
    static final String NECTAR = "nectar";
    /** The robot within this of where a stage's back-up ends = the back-up is done (Pedro stops a little short). */
    static final double BACKUP_DONE_IN = 2;

    private final Alliance alliance;
    private final int maxBalls;
    private BallPlan plan = BallPlan.EMPTY;
    private List<FloorBall> known = new ArrayList<>();
    /** The nectar known at the last plan or check. */
    private List<FloorBall> knownNectar = new ArrayList<>();
    /** nectarChanged()'s matching marks, reused (it runs every loop while nectar is in view). */
    private boolean[] usedNow = new boolean[0];
    private boolean[] usedKnown = new boolean[0];
    private final List<FloorBall> taken = new ArrayList<>();
    private long lastCheckMs;
    private boolean boundary;
    private int replans;
    private int safetyReplans;
    private String safetyReason = "";
    private boolean held;
    /** Where the robot is along the current plan: its stage, and the nearest sample of that stage (forward only). */
    private int stage;
    private int sample;
    /** The current stage's back-up is done (or it has none to do). */
    private boolean backedUp;

    Replanner(Alliance alliance, int maxBalls) {
        this.alliance = alliance;
        this.maxBalls = maxBalls;
    }

    /** The first plan, made at nowMs from these balls (no nectar seen). */
    void start(BallPlan first, List<FloorBall> seen, long nowMs) {
        start(first, seen, Collections.<FloorBall>emptyList(), nowMs);
    }

    /** The first plan, made at nowMs from these balls, clear of this nectar. */
    void start(BallPlan first, List<FloorBall> seen, List<FloorBall> nectar, long nowMs) {
        plan = first == null ? BallPlan.EMPTY : first;
        known = new ArrayList<>(seen);
        knownNectar = new ArrayList<>(nectar);
        lastCheckMs = nowMs;
        stage = 0;
        sample = 0;
        backedUp = false;
    }

    /** A stage just ended (the next one is starting): the next check may run at once. */
    void boundary() {
        boundary = true;
        stage++;
        sample = 0;
        backedUp = false;
    }

    /** Moves the progress along the current stage to the sample nearest the live pose (never back). */
    private void advance(Pose live) {
        if (stage >= plan.stageCount() || !backupDone(live)) {
            return;
        }
        List<Pose> s = plan.stages().get(stage).samples();
        int i = Math.min(sample, Math.max(0, s.size() - 1));
        while (i + 1 < s.size() && dist(s.get(i + 1), live) <= dist(s.get(i), live)) {
            i++;
        }
        sample = i;
    }

    /**
     * The current stage has no back-up, or the robot has been within BACKUP_DONE_IN of where it ends (latched until
     * the next stage or plan).
     */
    private boolean backupDone(Pose live) {
        if (!backedUp && stage < plan.stageCount()) {
            BallCurve c = plan.stages().get(stage);
            // Never more than half the back-up, or a short one would count as done before it began.
            backedUp = c.backup() <= 0 || dist(c.backupEnd(), live) <= Math.min(BACKUP_DONE_IN, c.backup() / 2);
        }
        return backedUp;
    }

    private static double dist(Pose a, Pose b) {
        return Math.hypot(a.x() - b.x(), a.y() - b.y());
    }

    /** Marks every planned or seen ball now in the intake opening at the live pose as taken. */
    void markTaken(Pose live, List<FloorBall> seen) {
        backupDone(live);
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

    /**
     * The plan to switch to now (it is then the current plan), or null to keep driving the current one. After a
     * hold (held()) it is always null: the caller ends the pickup where the robot is.
     */
    BallPlan check(Pose live, List<FloorBall> seen, long nowMs) {
        return check(live, seen, Collections.<FloorBall>emptyList(), nowMs);
    }

    /**
     * check() with the nectar seen now: a nectar new since the last plan or check (or one that moved more than
     * REPLAN_SHIFT_IN) is a change, and checks at once (no REPLAN_MIN_MS wait); if the rest of the plan then comes
     * too close to any nectar it is a SAFETY re-plan (reason NECTAR) clear of all of it, or a hold.
     */
    BallPlan check(Pose live, List<FloorBall> seen, List<FloorBall> nectar, long nowMs) {
        if (held) {
            return null;
        }
        boolean nectarNews = nectarChanged(nectar);
        if (!boundary && !nectarNews && nowMs - lastCheckMs < FloorCommands.REPLAN_MIN_MS) {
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
        if (!nectarNews && !changed(left)) {
            return null;
        }
        known = left;
        knownNectar = new ArrayList<>(nectar);
        // Leave out balls the robot is already over (inside the footprint at the live pose).
        double hx = Math.cos(live.heading());
        double hy = Math.sin(live.heading());
        List<FloorBall> ahead = new ArrayList<>();
        for (FloorBall b : left) {
            if (BallPicker.coverage(live.x(), live.y(), hx, hy, b.x, b.y) == BallPicker.CLEAR) {
                ahead.add(b);
            }
        }
        // A ball left out for being under the robot: a re-plan must not back away and uncover it.
        boolean backups = ahead.size() == left.size();
        advance(live);
        int room = maxBalls - taken.size();
        BallPicker.Rest rest = BallPicker.rest(plan, stage, sample, backedUp, ahead, nectar, alliance);
        int still = rest.taken.size();
        boolean bump = !rest.bumped.isEmpty();
        boolean nearNectar = !rest.nectar.isEmpty();
        if (nearNectar || bump || still > room) {
            FloorBall firstExtra = still > Math.max(0, room) ? rest.taken.get(Math.max(0, room)) : null;
            String reason = nearNectar ? NECTAR : bump ? BUMP : EXTRAS;
            return safety(live, ahead, nectar, room, reason, firstExtra, backups);
        }
        if (replans >= FloorCommands.MAX_REPLANS || room <= still) {
            return null;
        }
        BallPlan next = planFrom(live, ahead, nectar, room, backups);
        if (next == null || BallPicker.compareCounts(taken.size() + next.covered().size(), taken.size() + still,
                maxBalls) <= 0) {
            return null;
        }
        replans++;
        return switchTo(next);
    }

    /**
     * The rest of the plan is no longer allowed (it would take more than the room left, or push a ball): any valid
     * plan from the live pose (the planner never exceeds the room) beats it, however few it takes. With none (or the
     * safety cap used up): hold here, at once. firstExtra: the first ball the rest would take past the room (null for
     * a push only); if the robot is already within ROBOT_FRONT_IN + GRAB_AHEAD_IN of it, the hold may be too late to
     * leave it, and the reason says "late".
     */
    private BallPlan safety(Pose live, List<FloorBall> ahead, List<FloorBall> nectar, int room, String reason,
                            FloorBall firstExtra, boolean backups) {
        BallPlan next = safetyReplans >= FloorCommands.MAX_SAFETY_REPLANS ? null
                : planFrom(live, ahead, nectar, room, backups);
        if (next != null && !next.isEmpty()) {
            safetyReplans++;
            safetyReason = reason;
            return switchTo(next);
        }
        held = true;
        safetyReason = reason;
        if (firstExtra != null && Math.hypot(firstExtra.x - live.x(), firstExtra.y - live.y())
                <= Field.ROBOT_FRONT_IN + BallPicker.GRAB_AHEAD_IN) {
            safetyReason = reason + " (late)";
        }
        return null;
    }

    private BallPlan planFrom(Pose live, List<FloorBall> balls, List<FloorBall> nectar, int room, boolean backups) {
        if (room <= 0) {
            return BallPlan.EMPTY;
        }
        try {
            // Mid-drive: stage 1 may back up over the floor just driven (unless a ball was left out under the robot).
            return BallPicker.plan(live, balls, nectar, alliance, room, backups, backups);
        } catch (RuntimeException e) {
            return null;
        }
    }

    private BallPlan switchTo(BallPlan next) {
        plan = next;
        stage = 0;
        sample = 0;
        backedUp = false;
        return next;
    }

    /**
     * Something changed since the last plan or check: a ball now left over after each known ball takes at most one
     * ball now (nearest pairs first, within SCAN_MERGE_IN), or a planned ball that moved.
     */
    private boolean changed(List<FloorBall> left) {
        if (unmatched(left, known)) {
            return true;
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

    /**
     * A nectar now that is new (left over after matching, as unmatched()) or that moved more than REPLAN_SHIFT_IN
     * from the known nectar nearest it within SCAN_MERGE_IN.
     */
    private boolean nectarChanged(List<FloorBall> nectar) {
        if (nectar.isEmpty()) {
            return false;
        }
        // Runs every loop while nectar is in view: the matching marks reuse two arrays (no allocation).
        if (usedNow.length < nectar.size()) {
            usedNow = new boolean[nectar.size() * 2];
        }
        if (usedKnown.length < knownNectar.size()) {
            usedKnown = new boolean[knownNectar.size() * 2];
        }
        if (unmatched(nectar, knownNectar, usedNow, usedKnown)) {
            return true;
        }
        for (FloorBall n : nectar) {
            int i = near(knownNectar, n, FloorCommands.SCAN_MERGE_IN);
            if (i >= 0 && Math.hypot(knownNectar.get(i).x - n.x, knownNectar.get(i).y - n.y)
                    > FloorCommands.REPLAN_SHIFT_IN) {
                return true;
            }
        }
        return false;
    }

    /** True if some ball now is left over once each known ball has taken the nearest unclaimed one within range. */
    private static boolean unmatched(List<FloorBall> now, List<FloorBall> known) {
        return unmatched(now, known, new boolean[now.size()], new boolean[known.size()]);
    }

    /** unmatched() with the marks in these arrays (at least now.size() and known.size() long; cleared here). */
    private static boolean unmatched(List<FloorBall> now, List<FloorBall> known, boolean[] usedNow,
                                     boolean[] usedKnown) {
        Arrays.fill(usedNow, false);
        Arrays.fill(usedKnown, false);
        double radius = FloorCommands.SCAN_MERGE_IN;
        while (true) {
            int bi = -1;
            int bj = -1;
            double bd = radius;
            for (int i = 0; i < now.size(); i++) {
                if (usedNow[i]) {
                    continue;
                }
                for (int j = 0; j < known.size(); j++) {
                    if (usedKnown[j]) {
                        continue;
                    }
                    double d = Math.hypot(now.get(i).x - known.get(j).x, now.get(i).y - known.get(j).y);
                    if (d < bd) {
                        bd = d;
                        bi = i;
                        bj = j;
                    }
                }
            }
            if (bi < 0) {
                break;
            }
            usedNow[bi] = true;
            usedKnown[bj] = true;
        }
        for (int i = 0; i < now.size(); i++) {
            if (!usedNow[i]) {
                return true;
            }
        }
        return false;
    }

    /** Plans switched to by the old rule (more balls), not counting safety re-plans. */
    int replans() {
        return replans;
    }

    /** Safety plan switches (the rest of the plan took extras or pushed a ball). */
    int safetyReplans() {
        return safetyReplans;
    }

    /** Why the last safety re-plan or hold came: NECTAR, EXTRAS, BUMP (+ " (late)" for a late hold), or "". */
    String safetyReason() {
        return safetyReason;
    }

    /** The rest of the plan was not allowed and no valid plan exists: the pickup must end where the robot is. */
    boolean held() {
        return held;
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
