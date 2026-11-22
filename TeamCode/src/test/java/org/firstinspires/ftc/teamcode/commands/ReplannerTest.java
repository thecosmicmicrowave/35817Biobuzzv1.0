package org.firstinspires.ftc.teamcode.commands;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.vision.BallGeometry;
import org.firstinspires.ftc.teamcode.vision.BallPicker;
import org.firstinspires.ftc.teamcode.vision.BallPlan;
import org.firstinspires.ftc.teamcode.vision.FloorBall;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

public class ReplannerTest {

    private static final Pose START = new Pose(110, 30, Math.PI / 2);
    private static final FloorBall A = new FloorBall(110, 50);
    private static final FloorBall B = new FloorBall(112, 62);
    /** Out of the camera's range at the start, seen once the robot is moving. */
    private static final FloorBall LATE = new FloorBall(111, 80);
    private double savedMin;
    private int savedMax;
    private int savedSafety;

    @Before
    public void setUp() {
        savedMin = FloorCommands.REPLAN_MIN_MS;
        savedMax = FloorCommands.MAX_REPLANS;
        savedSafety = FloorCommands.MAX_SAFETY_REPLANS;
        FloorCommands.REPLAN_MIN_MS = 500;
        FloorCommands.MAX_REPLANS = 2;
        FloorCommands.MAX_SAFETY_REPLANS = 2;
    }

    @After
    public void tearDown() {
        FloorCommands.REPLAN_MIN_MS = savedMin;
        FloorCommands.MAX_REPLANS = savedMax;
        FloorCommands.MAX_SAFETY_REPLANS = savedSafety;
    }

    private static List<FloorBall> balls(FloorBall... b) {
        return new ArrayList<>(Arrays.asList(b));
    }

    private static Replanner started(int maxBalls) {
        Replanner r = new Replanner(Alliance.BLUE, maxBalls);
        BallPlan first = BallPicker.plan(START, balls(A, B), Alliance.BLUE, maxBalls);
        assertEquals(2, first.covered().size());
        r.start(first, balls(A, B), 0);
        return r;
    }

    private static final Pose MOVING = new Pose(110, 36, Math.PI / 2);

    @Test
    public void aBallSeenOnlyAfterTheDriveBeganIsAddedWhenItRaisesTheCount() {
        Replanner r = started(4);
        BallPlan next = r.check(MOVING, balls(A, B, LATE), 600);
        assertNotNull(next);
        assertEquals(3, next.covered().size());
        assertEquals(1, r.replans());
        // The new plan starts from the live pose.
        assertEquals(MOVING.x(), next.stages().get(0).start().x(), 1e-9);
        assertEquals(MOVING.y(), next.stages().get(0).start().y(), 1e-9);
        assertTrue(next == r.plan());
    }

    @Test
    public void nothingNewMeansNoReplan() {
        Replanner r = started(4);
        assertNull(r.check(MOVING, balls(A, B), 600));
        assertEquals(0, r.replans());
    }

    @Test
    public void checksComeAtMostEveryReplanMinMsOrAtAStageEnd() {
        Replanner r = started(4);
        assertNull("too soon", r.check(MOVING, balls(A, B, LATE), 300));
        r.boundary();
        assertNotNull("a stage just ended", r.check(MOVING, balls(A, B, LATE), 310));
        FloorBall later = new FloorBall(108, 95);
        assertNull("too soon after the last check", r.check(new Pose(110, 45, Math.PI / 2), balls(A, B, LATE, later),
                700));
    }

    @Test
    public void neverMoreThanMaxReplans() {
        FloorCommands.MAX_REPLANS = 1;
        Replanner r = started(4);
        assertNotNull(r.check(MOVING, balls(A, B, LATE), 600));
        FloorBall later = new FloorBall(108, 95);
        assertNull(r.check(new Pose(110, 40, Math.PI / 2), balls(A, B, LATE, later), 1200));
        assertEquals(1, r.replans());
    }

    @Test
    public void aNewBallThatAddsNothingKeepsThePlan() {
        Replanner r = started(4);
        BallPlan first = r.plan();
        // On red's half: the plan cannot take it.
        assertNull(r.check(MOVING, balls(A, B, new FloorBall(40, 60)), 600));
        assertTrue(first == r.plan());
        assertEquals(0, r.replans());
    }

    @Test
    public void takenBallsFillTheHopperAndAreNotPlannedAgain() {
        // Room for 2: one taken, so the new plan may take only 1 more, which is not more than the 1 still planned.
        Replanner r = started(2);
        Pose atA = new Pose(110, 50 - 5, Math.PI / 2);
        r.markTaken(atA, balls(A, B, LATE));
        assertEquals(1, r.taken().size());
        assertEquals(1, r.remaining());
        assertNull(r.check(new Pose(110, 46, Math.PI / 2), balls(A, B, LATE), 600));

        // Room for 3: one taken, two more allowed (B and LATE) beats the one planned; A is not aimed at again.
        Replanner roomy = started(3);
        roomy.markTaken(atA, balls(A, B, LATE));
        BallPlan next = roomy.check(new Pose(110, 46, Math.PI / 2), balls(A, B, LATE), 600);
        assertNotNull(next);
        assertEquals(2, next.covered().size());
        for (FloorBall b : next.covered()) {
            assertTrue("aims at the taken ball again", Math.hypot(b.x - A.x, b.y - A.y) > 1);
        }
        assertEquals(3, roomy.allCovered().size());
    }

    // ---- Fix 9: the safety re-plan (the rest of the plan judged against the balls seen now) ----

    private static final double D = 2 * BallGeometry.BALL_RADIUS_IN;
    private static final FloorBall C1 = new FloorBall(110, 45);
    private static final FloorBall C2 = new FloorBall(110, 55);
    private static final FloorBall C3 = new FloorBall(110, 65);
    /** Seen from far away as one ball at its middle; up close, three touching balls side by side. */
    private static final FloorBall CLUSTER_AS_ONE = new FloorBall(110, 82);
    private static final FloorBall SIDE = new FloorBall(122, 74);
    private static final Pose CLUSTER_START = new Pose(110, 24, Math.PI / 2);
    private static final Pose CLUSTER_MOVING = new Pose(110, 32, Math.PI / 2);

    private static List<FloorBall> clusterSplit() {
        return balls(new FloorBall(110 - D, 82), new FloorBall(110, 82), new FloorBall(110 + D, 82));
    }

    private static boolean takesAny(BallPlan plan, List<FloorBall> balls) {
        for (FloorBall c : plan.covered()) {
            for (FloorBall b : balls) {
                if (Math.hypot(c.x - b.x, c.y - b.y) < 1) {
                    return true;
                }
            }
        }
        return false;
    }

    private static Replanner clusterStarted(List<FloorBall> seen) {
        Replanner r = new Replanner(Alliance.BLUE, 4);
        BallPlan first = BallPicker.plan(CLUSTER_START, seen, Alliance.BLUE, 4);
        assertEquals(4, first.covered().size());
        assertTrue("the first plan must run through the far 'ball'", takesAny(first, balls(CLUSTER_AS_ONE)));
        r.start(first, seen, 0);
        return r;
    }

    @Test
    public void aClusterThatSplitsMidDriveIsAvoidedWhenFourWithoutExtrasExist() {
        Replanner r = clusterStarted(balls(C1, C2, C3, CLUSTER_AS_ONE, SIDE));
        List<FloorBall> now = balls(C1, C2, C3, SIDE);
        now.addAll(clusterSplit());
        BallPlan next = r.check(CLUSTER_MOVING, now, 600);
        assertNotNull("the rest would take 6 with room for 4: re-plan", next);
        assertEquals(4, next.covered().size());
        assertFalse("the new plan still takes the cluster", takesAny(next, clusterSplit()));
        assertEquals(1, r.safetyReplans());
        assertEquals("extras", r.safetyReason());
        assertEquals(0, r.replans());
        assertFalse(r.held());
        assertTrue(next == r.plan());
    }

    @Test
    public void aClusterThatSplitsWithNoWayAroundStopsShort() {
        // No side ball: the cluster comes whole (any pass takes all three or pushes one), so no 4-ball plan exists.
        // Never more than 4: the new plan takes the column and stops short of the cluster.
        Replanner r = clusterStarted(balls(C1, C2, C3, CLUSTER_AS_ONE));
        List<FloorBall> now = balls(C1, C2, C3);
        now.addAll(clusterSplit());
        BallPlan next = r.check(CLUSTER_MOVING, now, 600);
        assertNotNull(next);
        assertEquals(3, next.covered().size());
        assertFalse(takesAny(next, clusterSplit()));
        assertTrue(BallPicker.rest(next, 0, 0, now, Alliance.BLUE).taken.size() <= 4);
        assertFalse(r.held());
        assertEquals(1, r.safetyReplans());
        assertEquals("extras", r.safetyReason());
    }

    @Test
    public void extrasWithNoValidPlanHoldBeforeTheExtraBalls() {
        // Three taken, room 1 left; the "one ball" ahead splits into three: any pass takes all three (or pushes
        // one), so no valid plan is left. Hold now, while the cluster is still out of the grab zone's reach.
        Replanner r = clusterStarted(balls(C1, C2, C3, CLUSTER_AS_ONE));
        Pose atC3 = new Pose(110, 60, Math.PI / 2);
        r.markTaken(new Pose(110, 42, Math.PI / 2), balls(C1, C2, C3));
        r.markTaken(new Pose(110, 52, Math.PI / 2), balls(C1, C2, C3));
        r.markTaken(atC3, balls(C1, C2, C3));
        assertEquals(3, r.taken().size());
        List<FloorBall> now = balls(C1, C2, C3);
        now.addAll(clusterSplit());
        assertNull(r.check(atC3, now, 600));
        assertTrue(r.held());
        assertEquals("extras", r.safetyReason());
        // Held short of the cluster: nearest cluster ball beyond the front bumper + GRAB_AHEAD_IN.
        for (FloorBall b : clusterSplit()) {
            assertFalse(BallPicker.inGrabZone(atC3.x(), atC3.y(), 0, 1, b.x, b.y));
            assertTrue(b.y - atC3.y() > org.firstinspires.ftc.teamcode.field.Field.ROBOT_FRONT_IN
                    + BallPicker.GRAB_AHEAD_IN);
        }
    }

    @Test
    public void maxReplansNeverBlocksASafetyReplan() {
        FloorCommands.MAX_REPLANS = 0;
        Replanner r = clusterStarted(balls(C1, C2, C3, CLUSTER_AS_ONE, SIDE));
        List<FloorBall> now = balls(C1, C2, C3, SIDE);
        now.addAll(clusterSplit());
        assertNotNull(r.check(CLUSTER_MOVING, now, 600));
        assertEquals(1, r.safetyReplans());
    }

    @Test
    public void safetyReplansHaveTheirOwnCap() {
        FloorCommands.MAX_SAFETY_REPLANS = 0;
        Replanner r = clusterStarted(balls(C1, C2, C3, CLUSTER_AS_ONE, SIDE));
        List<FloorBall> now = balls(C1, C2, C3, SIDE);
        now.addAll(clusterSplit());
        assertNull(r.check(CLUSTER_MOVING, now, 600));
        assertEquals(0, r.safetyReplans());
        assertTrue("no re-plan allowed and the rest takes too many: hold", r.held());
    }

    @Test
    public void aNewBallTheRestWouldPushIsPlannedAround() {
        Replanner r = started(4);
        // Beside the line from A to B, under the side bumper.
        FloorBall pushed = new FloorBall(117, 56);
        List<FloorBall> now = balls(A, B, pushed);
        assertFalse("the test needs the first plan to push it",
                BallPicker.rest(r.plan(), 0, 0, now, Alliance.BLUE).bumped.isEmpty());
        BallPlan next = r.check(MOVING, now, 600);
        assertNotNull(next);
        assertTrue(BallPicker.rest(next, 0, 0, now, Alliance.BLUE).bumped.isEmpty());
        assertEquals("bump", r.safetyReason());
        assertEquals(1, r.safetyReplans());
        assertFalse(r.held());
    }

    @Test
    public void aBallTheRestWouldPushWithNoPlanLeftHolds() {
        // Room for 1, taken already; the run past it would push a ball seen only now: nothing can be planned (no room
        // left), so stop and hold rather than push it.
        Replanner r = new Replanner(Alliance.BLUE, 1);
        FloorBall only = new FloorBall(110, 50);
        BallPlan first = BallPicker.plan(START, balls(only), Alliance.BLUE, 1);
        assertEquals(1, first.covered().size());
        r.start(first, balls(only), 0);
        Pose over = new Pose(110, 42, Math.PI / 2);
        r.markTaken(over, balls(only));
        assertEquals(1, r.taken().size());
        FloorBall pushed = new FloorBall(116.5, 52.5);
        assertNull(r.check(over, balls(only, pushed), 600));
        assertTrue(r.held());
        assertEquals("bump", r.safetyReason());
        assertNull("held: no more checks", r.check(over, balls(only, pushed, LATE), 1200));
    }
}
