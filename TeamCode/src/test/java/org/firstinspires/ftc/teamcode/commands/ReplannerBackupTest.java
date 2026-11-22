package org.firstinspires.ftc.teamcode.commands;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.vision.BallCurve;
import org.firstinspires.ftc.teamcode.vision.BallPicker;
import org.firstinspires.ftc.teamcode.vision.BallPlan;
import org.firstinspires.ftc.teamcode.vision.FloorBall;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/** Fix 10: the re-plan / safety check understands a stage that starts with a back-up. */
public class ReplannerBackupTest {

    private boolean savedPractice;
    private double savedMin;

    @Before
    public void setUp() {
        savedPractice = BallPicker.practice;
        savedMin = FloorCommands.REPLAN_MIN_MS;
        BallPicker.practice = true;
        FloorCommands.REPLAN_MIN_MS = 500;
    }

    @After
    public void tearDown() {
        BallPicker.practice = savedPractice;
        FloorCommands.REPLAN_MIN_MS = savedMin;
    }

    private static final Pose START = new Pose(110, 30, Math.PI / 2);

    private static List<FloorBall> robotCase() {
        return new ArrayList<>(Arrays.asList(new FloorBall(107.5, 54.3), new FloorBall(114.0, 59.2),
                new FloorBall(101.2, 58.6), new FloorBall(113.4, 69.1)));
    }

    /** The robot case, stage 1 driven (its balls taken), stage 2 begun: the robot is part-way along the back-up. */
    private static Replanner inTheBackUp(BallPlan plan, List<FloorBall> balls) {
        Replanner r = new Replanner(Alliance.BLUE, 4);
        r.start(plan, balls, 0);
        for (Pose p : plan.stages().get(0).samples()) {
            r.markTaken(p, balls);
        }
        assertEquals("stage 1 takes 2", 2, r.taken().size());
        r.boundary();
        return r;
    }

    private static List<FloorBall> left(List<FloorBall> balls, BallPlan plan) {
        List<FloorBall> out = new ArrayList<>();
        for (FloorBall b : balls) {
            boolean taken = false;
            for (FloorBall t : plan.stages().get(0).covered()) {
                taken |= Math.hypot(t.x - b.x, t.y - b.y) < 1e-6;
            }
            if (!taken) {
                out.add(b);
            }
        }
        return out;
    }

    @Test
    public void aBallSeenBehindTheRestOfTheBackUpIsAPush() {
        List<FloorBall> balls = robotCase();
        BallPlan plan = BallPicker.plan(START, balls, Alliance.BLUE, 4);
        assertTrue(plan.stageCount() == 2 && plan.stages().get(1).backup() > 0);
        BallCurve s2 = plan.stages().get(1);
        Replanner r = inTheBackUp(plan, balls);
        List<Pose> back = s2.backupSamples();
        Pose live = back.get(1);
        r.markTaken(live, balls);
        // Just behind the back bumper where the back-up ends: the rest of the back-up would push it.
        Pose end = s2.backupEnd();
        FloorBall behind = new FloorBall(end.x() - Math.cos(end.heading()) * (Field.ROBOT_BACK_IN - 1),
                end.y() - Math.sin(end.heading()) * (Field.ROBOT_BACK_IN - 1));
        List<FloorBall> seen = left(balls, plan);
        seen.add(behind);
        r.check(live, seen, 0);
        System.out.printf(Locale.US, "Back-up push: safety %d (%s), held %s%n", r.safetyReplans(), r.safetyReason(),
                r.held());
        assertTrue("reason " + r.safetyReason(), r.safetyReason().startsWith(Replanner.BUMP));
    }

    @Test
    public void nothingNewWhileBackingKeepsThePlan() {
        List<FloorBall> balls = robotCase();
        BallPlan plan = BallPicker.plan(START, balls, Alliance.BLUE, 4);
        BallCurve s2 = plan.stages().get(1);
        Replanner r = inTheBackUp(plan, balls);
        for (Pose p : s2.backupSamples()) {
            r.markTaken(p, balls);
            assertNull(r.check(p, left(balls, plan), 0));
        }
        assertEquals("", r.safetyReason());
        assertTrue(r.plan() == plan);
    }

    @Test
    public void theNewBallMovesThePlanOnlyWhenTheRestOfTheBackUpReachesIt() {
        // A new ball far behind the back-up (out of its reach): the rest is still allowed, no safety re-plan.
        List<FloorBall> balls = robotCase();
        BallPlan plan = BallPicker.plan(START, balls, Alliance.BLUE, 4);
        BallCurve s2 = plan.stages().get(1);
        Replanner r = inTheBackUp(plan, balls);
        Pose live = s2.backupSamples().get(1);
        r.markTaken(live, balls);
        Pose end = s2.backupEnd();
        FloorBall far = new FloorBall(end.x() - Math.cos(end.heading()) * (Field.ROBOT_BACK_IN + 6),
                end.y() - Math.sin(end.heading()) * (Field.ROBOT_BACK_IN + 6));
        List<FloorBall> seen = left(balls, plan);
        seen.add(far);
        r.check(live, seen, 0);
        assertEquals("", r.safetyReason());
    }
}
