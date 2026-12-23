package org.firstinspires.ftc.teamcode.commands;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.vision.BallPicker;
import org.firstinspires.ftc.teamcode.vision.BallPlan;
import org.firstinspires.ftc.teamcode.vision.FloorBall;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/** A nectar seen while driving: on the route it forces a safety re-plan around it or a hold; off it, nothing. */
public class ReplannerNectarTest {

    private static final Pose START = new Pose(110, 30, Math.PI / 2);
    private static final FloorBall A = new FloorBall(110, 50);
    private static final FloorBall B = new FloorBall(112, 62);
    private static final Pose MOVING = new Pose(110, 36, Math.PI / 2);
    private static final List<FloorBall> NONE = Collections.emptyList();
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

    private static Replanner started() {
        Replanner r = new Replanner(Alliance.BLUE, 4);
        BallPlan first = BallPicker.plan(START, balls(A, B), NONE, Alliance.BLUE, 4);
        assertEquals(2, first.covered().size());
        r.start(first, balls(A, B), NONE, 0);
        return r;
    }

    @Test
    public void aNectarAppearingOnTheRouteForcesAReplanOrAHold() {
        Replanner r = started();
        FloorBall nectar = new FloorBall(111, 57);
        assertFalse("the plan drives over it", BallPicker.rest(r.plan(), 0, 0, false, balls(A, B), balls(nectar),
                Alliance.BLUE).nectar.isEmpty());
        BallPlan next = r.check(MOVING, balls(A, B), balls(nectar), 600);
        assertTrue("switched or held", next != null || r.held());
        assertTrue(r.safetyReason(), r.safetyReason().startsWith(Replanner.NECTAR));
        if (next != null) {
            assertTrue(BallPicker.rest(next, 0, 0, false, balls(A, B), balls(nectar), Alliance.BLUE).nectar
                    .isEmpty());
            assertEquals(1, r.safetyReplans());
        }
    }

    @Test
    public void aNectarAheadOfTheRobotWithNoWayAroundHolds() {
        Replanner r = started();
        // Right in front of the bumper: every plan from here touches it.
        FloorBall nectar = new FloorBall(110, MOVING.y() + 12);
        assertNull(r.check(MOVING, balls(A, B), balls(nectar), 600));
        assertTrue(r.held());
        assertTrue(r.safetyReason(), r.safetyReason().startsWith(Replanner.NECTAR));
    }

    @Test
    public void aNectarOffTheRouteChangesNothing() {
        Replanner r = started();
        BallPlan first = r.plan();
        assertNull(r.check(MOVING, balls(A, B), balls(new FloorBall(135, 100)), 600));
        assertFalse(r.held());
        assertTrue(first == r.plan());
        assertEquals(0, r.safetyReplans());
    }

    @Test
    public void aKnownNectarThatHasNotMovedIsNoChange() {
        Replanner r = new Replanner(Alliance.BLUE, 4);
        FloorBall nectar = new FloorBall(135, 100);
        BallPlan first = BallPicker.plan(START, balls(A, B), balls(nectar), Alliance.BLUE, 4);
        r.start(first, balls(A, B), balls(nectar), 0);
        assertNull(r.check(MOVING, balls(A, B), balls(new FloorBall(135.5, 100.2)), 600));
        assertFalse(r.held());
    }

    @Test
    public void aNectarThatMovesOntoTheRouteIsAChange() {
        Replanner r = new Replanner(Alliance.BLUE, 4);
        // First seen just clear of the route, then (closer, better placed) on it: 9 in and 12.5 in to the right of
        // the route's middle (the footprint is 8.06 in wide each side, the clearance 3.8 in).
        BallPlan plain = BallPicker.plan(START, balls(A, B), NONE, Alliance.BLUE, 4);
        List<Pose> s = plain.stages().get(0).samples();
        Pose mid = s.get(s.size() / 2);
        double rx = Math.sin(mid.heading());
        double ry = -Math.cos(mid.heading());
        FloorBall far = new FloorBall(mid.x() + 12.5 * rx, mid.y() + 12.5 * ry);
        FloorBall moved = new FloorBall(mid.x() + 9 * rx, mid.y() + 9 * ry);
        BallPlan first = BallPicker.plan(START, balls(A, B), balls(far), Alliance.BLUE, 4);
        assertEquals(2, first.covered().size());
        r.start(first, balls(A, B), balls(far), 0);
        assertTrue(Math.hypot(moved.x - far.x, moved.y - far.y) < FloorCommands.SCAN_MERGE_IN);
        assertFalse(BallPicker.rest(first, 0, 0, false, balls(A, B), balls(moved), Alliance.BLUE).nectar.isEmpty());
        BallPlan next = r.check(MOVING, balls(A, B), balls(moved), 600);
        assertTrue("switched or held", next != null || r.held());
    }
}
