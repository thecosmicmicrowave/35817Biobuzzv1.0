package org.firstinspires.ftc.teamcode.commands;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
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
import java.util.List;

public class ReplannerTest {

    private static final Pose START = new Pose(110, 30, Math.PI / 2);
    private static final FloorBall A = new FloorBall(110, 50);
    private static final FloorBall B = new FloorBall(112, 62);
    /** Out of the camera's range at the start, seen once the robot is moving. */
    private static final FloorBall LATE = new FloorBall(111, 80);
    private double savedMin;
    private int savedMax;

    @Before
    public void setUp() {
        savedMin = FloorCommands.REPLAN_MIN_MS;
        savedMax = FloorCommands.MAX_REPLANS;
        FloorCommands.REPLAN_MIN_MS = 500;
        FloorCommands.MAX_REPLANS = 2;
    }

    @After
    public void tearDown() {
        FloorCommands.REPLAN_MIN_MS = savedMin;
        FloorCommands.MAX_REPLANS = savedMax;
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
}
