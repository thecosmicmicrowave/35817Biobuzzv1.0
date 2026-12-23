package org.firstinspires.ftc.teamcode.vision;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.field.FieldObstacles;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import java.util.Random;

/**
 * Fix 10: a stage may start with a straight back-up (BACKUP_OPTIONS_IN) before its turn in place and curve, so tight
 * layouts still get 4. The back-up may not push a ball still on the floor, nor (on the real field) leave the field.
 */
public class BallPickerBackupTest {

    private double[] saved;
    private int savedMax;
    private double[] savedFrame;
    private double[] savedObstacles;
    private double[] savedOptions;
    private boolean savedPractice;

    @Before
    public void setUp() {
        saved = new double[] {BallPicker.MIN_RADIUS_IN, BallPicker.END_PAST_IN, BallPicker.GRAB_AHEAD_IN,
                BallPicker.INTAKE_WIDTH_IN, BallPicker.EDGE_GRAB_IN, BallPicker.MERGE_IN, BallPicker.BACKUP_COST_IN};
        savedMax = BallPicker.MAX_BALLS;
        savedOptions = BallPicker.BACKUP_OPTIONS_IN.clone();
        savedPractice = BallPicker.practice;
        BallPicker.MIN_RADIUS_IN = 12;
        BallPicker.END_PAST_IN = 3;
        BallPicker.GRAB_AHEAD_IN = 6;
        BallPicker.INTAKE_WIDTH_IN = 12.75;
        BallPicker.EDGE_GRAB_IN = 0;
        BallPicker.MERGE_IN = 2;
        BallPicker.BACKUP_COST_IN = 6;
        BallPicker.BACKUP_OPTIONS_IN = new double[] {6, 12};
        BallPicker.MAX_BALLS = 4;
        BallPicker.practice = false;
        savedFrame = new double[] {Field.FRAME_MIN_X, Field.FRAME_MAX_X, Field.FRAME_MIN_Y, Field.FRAME_MAX_Y};
        Field.FRAME_MIN_X = 52.5 - (144 - Field.SIZE_IN) / 2;
        Field.FRAME_MAX_X = 91.5 - (144 - Field.SIZE_IN) / 2;
        Field.FRAME_MIN_Y = 47.3 - (144 - Field.SIZE_IN) / 2;
        Field.FRAME_MAX_Y = 96.7 - (144 - Field.SIZE_IN) / 2;
        savedObstacles = FieldObstacles.openFloor(); // open floor; obstacle tests put the real ones back
    }

    @After
    public void tearDown() {
        BallPicker.MIN_RADIUS_IN = saved[0];
        BallPicker.END_PAST_IN = saved[1];
        BallPicker.GRAB_AHEAD_IN = saved[2];
        BallPicker.INTAKE_WIDTH_IN = saved[3];
        BallPicker.EDGE_GRAB_IN = saved[4];
        BallPicker.MERGE_IN = saved[5];
        BallPicker.BACKUP_COST_IN = saved[6];
        BallPicker.BACKUP_OPTIONS_IN = savedOptions;
        BallPicker.MAX_BALLS = savedMax;
        BallPicker.practice = savedPractice;
        Field.FRAME_MIN_X = savedFrame[0];
        Field.FRAME_MAX_X = savedFrame[1];
        Field.FRAME_MIN_Y = savedFrame[2];
        Field.FRAME_MAX_Y = savedFrame[3];
        FieldObstacles.restore(savedObstacles);
    }

    /** The robot case (practice tiles, blue): a left pair and a right pair, too tight for one curve or a turn. */
    static List<FloorBall> robotCase() {
        return new ArrayList<>(Arrays.asList(new FloorBall(107.5, 54.3), new FloorBall(114.0, 59.2),
                new FloorBall(101.2, 58.6), new FloorBall(113.4, 69.1)));
    }

    private static Pose start(double y) {
        return new Pose(110, y, Math.PI / 2);
    }

    private static String describe(BallPlan plan) {
        StringBuilder sb = new StringBuilder();
        sb.append(plan.covered().size()).append(" in ").append(plan.stageCount()).append(" stage(s):");
        for (BallCurve c : plan.stages()) {
            sb.append(String.format(Locale.US, " [back %.0f, turn %s, %d aim(s), takes %d, cost %.1f]", c.backup(),
                    c.startTurn(), c.aimCount(), c.covered().size(), c.cost()));
        }
        return sb.toString();
    }

    /** Every back-up pose of every stage is CLEAR of every ball still on the floor then (walked here, not trusted). */
    private static void assertBackupsClear(String name, BallPlan plan, List<FloorBall> balls) {
        List<FloorBall> floor = new ArrayList<>(balls);
        for (BallCurve c : plan.stages()) {
            for (Pose p : c.backupSamples()) {
                for (FloorBall b : floor) {
                    assertEquals(name + ": back-up at (" + p.x() + ", " + p.y() + ") reaches ball (" + b.x + ", "
                                    + b.y + ")", BallPicker.CLEAR,
                            BallPicker.coverage(p.x(), p.y(), Math.cos(p.heading()), Math.sin(p.heading()), b.x, b.y));
                }
            }
            for (FloorBall t : c.covered()) {
                for (int i = 0; i < floor.size(); i++) {
                    if (Math.hypot(floor.get(i).x - t.x, floor.get(i).y - t.y) < 1e-6) {
                        floor.remove(i--);
                    }
                }
            }
        }
    }

    @Test
    public void robotCaseTakesFourInTwoStagesTheSecondStartingWithABackUp() {
        BallPicker.practice = true;
        for (double y : new double[] {30, 40}) {
            List<FloorBall> balls = robotCase();
            long t0 = System.nanoTime();
            BallPlan plan = BallPicker.plan(start(y), balls, Alliance.BLUE, 4);
            double ms = (System.nanoTime() - t0) / 1e6;
            String name = "start y " + y + ": " + describe(plan);
            System.out.printf(Locale.US, "Robot case, %s (%.1f ms)%n", name, ms);
            assertEquals(name, 4, plan.covered().size());
            assertEquals(name, 2, plan.stageCount());
            assertTrue(name, plan.stages().get(1).backup() > 0);
            // Stage 2 backs straight from where stage 1 ended, facing the way it ended.
            Pose end = plan.stages().get(0).end();
            Pose from = plan.stages().get(1).backupStart();
            assertEquals(name, end.x(), from.x(), 1e-6);
            assertEquals(name, end.y(), from.y(), 1e-6);
            assertEquals(name, 0, Math.sin(end.heading() - from.heading()), 1e-9);
            assertBackupsClear(name, plan, balls);
            BallPicker.Rest rest = BallPicker.rest(plan, 0, 0, balls, Alliance.BLUE);
            assertEquals(name + ": rest takes", 4, rest.taken.size());
            assertTrue(name + ": rest pushes " + rest.bumped.size(), rest.bumped.isEmpty());
        }
    }

    @Test
    public void robotCaseNeverTakesMoreThanFourAtAnyRadius() {
        BallPicker.practice = true;
        for (double y : new double[] {30, 40}) {
            for (double r = 6; r <= 12; r += 1) {
                BallPicker.MIN_RADIUS_IN = r;
                List<FloorBall> balls = robotCase();
                BallPlan plan = BallPicker.plan(start(y), balls, Alliance.BLUE, 4);
                String name = String.format(Locale.US, "y %.0f, radius %.0f: %s", y, r, describe(plan));
                System.out.println("Robot case, " + name);
                assertTrue(name, plan.covered().size() <= 4);
                assertEquals(name, 4, plan.covered().size());
                assertEquals(name + ": the initial plan never backs up first", 0, plan.stages().get(0).backup(), 0);
                assertSafetyAgrees(name, plan, balls);
                assertBackupsClear(name, plan, balls);
                plan = BallPicker.plan(start(y), balls, Alliance.BLUE, 3);
                assertTrue(name + " (room 3)", plan.covered().size() <= 3);
            }
        }
    }

    @Test
    public void aBackUpThatWouldReachABallBehindIsRejected() {
        BallPicker.practice = true;
        Pose at = new Pose(110, 60, Math.PI / 2);
        // Back bumper 6.87 in behind the centre: after 6 in of back-up a ball at y 49 is 5 in behind it, inside.
        List<FloorBall> behind = Arrays.asList(new FloorBall(110, 49));
        assertFalse(BallPicker.backupClear(at, 6, behind));
        assertTrue(BallPicker.backupClear(at, 6, Arrays.asList(new FloorBall(110, 46))));
        assertFalse(BallPicker.backupClear(at, 12, Arrays.asList(new FloorBall(110, 46))));
        // Off to the side by more than the half width: clear.
        assertTrue(BallPicker.backupClear(at, 12, Arrays.asList(new FloorBall(110 + Field.ROBOT_SIDE_IN + 0.5, 50))));
    }

    @Test
    public void thePlannerNeverBacksIntoABall() {
        BallPicker.practice = true;
        List<FloorBall> balls = robotCase();
        BallPlan free = BallPicker.plan(start(30), balls, Alliance.BLUE, 4);
        assertTrue(describe(free), free.stageCount() == 2 && free.stages().get(1).backup() > 0);
        // A 5th ball somewhere behind where stage 1 ends: whatever the plan becomes, no back-up reaches a ball.
        Pose e = free.stages().get(0).end();
        double tx = Math.cos(e.heading());
        double ty = Math.sin(e.heading());
        int backing = 0;
        for (double d = Field.ROBOT_BACK_IN + 1; d <= Field.ROBOT_BACK_IN + 13; d += 2) {
            for (double side = -4; side <= 4; side += 4) {
                FloorBall blocker = new FloorBall(e.x() - tx * d - ty * side, e.y() - ty * d + tx * side);
                if (side == 0 && d < Field.ROBOT_BACK_IN + 6) {
                    assertFalse(BallPicker.backupClear(e, 6, Arrays.asList(blocker)));
                }
                List<FloorBall> withBlocker = new ArrayList<>(balls);
                withBlocker.add(blocker);
                BallPlan plan = BallPicker.plan(start(30), withBlocker, Alliance.BLUE, 4);
                String name = String.format(Locale.US, "blocker (%.1f, %.1f): %s", blocker.x, blocker.y,
                        describe(plan));
                assertBackupsClear(name, plan, withBlocker);
                assertTrue(name, plan.covered().size() <= 4);
                for (BallCurve c : plan.stages()) {
                    backing += c.backup() > 0 ? 1 : 0;
                }
            }
        }
        System.out.println("Blocker sweep: stages that backed up " + backing);
    }

    @Test
    public void aBackUpIntoAWallOrOverTheCentreLineIsRejectedOnTheRealField() {
        BallPicker.practice = false;
        List<FloorBall> none = new ArrayList<>();
        // Back bumper 5.13 in from the wall: 6 in back puts it past WALL_MARGIN_IN.
        Pose nearWall = new Pose(110, 12, Math.PI / 2);
        assertTrue(BallPicker.backupClear(nearWall, 3, none));
        assertFalse(BallPicker.backupClear(nearWall, 6, none));
        // Facing +x at x 76: 12 in back puts the centre over the centre line (70.75).
        Pose nearMiddle = new Pose(76, 30, 0);
        assertTrue(BallPicker.backupClear(nearMiddle, 5, none));
        assertFalse(BallPicker.backupClear(nearMiddle, 12, none));
        BallPicker.practice = true;
        assertTrue(BallPicker.backupClear(nearWall, 6, none));
        assertTrue(BallPicker.backupClear(nearMiddle, 12, none));
    }

    @Test
    public void restCountsABallOnTheBackUpAsPushed() {
        BallPicker.practice = true;
        List<FloorBall> balls = robotCase();
        BallPlan plan = BallPicker.plan(start(30), balls, Alliance.BLUE, 4);
        assertTrue(describe(plan), plan.stageCount() == 2 && plan.stages().get(1).backup() > 0);
        BallCurve s2 = plan.stages().get(1);
        Pose mid = s2.backupSamples().get(s2.backupSamples().size() / 2);
        // A ball seen now just behind the back bumper part-way along the back-up.
        FloorBall late = new FloorBall(mid.x() - Math.cos(mid.heading()) * (Field.ROBOT_BACK_IN - 1),
                mid.y() - Math.sin(mid.heading()) * (Field.ROBOT_BACK_IN - 1));
        List<FloorBall> now = new ArrayList<>(balls);
        now.add(late);
        BallPicker.Rest rest = BallPicker.rest(plan, 1, 0, now, Alliance.BLUE);
        boolean pushed = false;
        for (FloorBall b : rest.bumped) {
            pushed |= Math.hypot(b.x - late.x, b.y - late.y) < 1e-6;
        }
        assertTrue("the ball behind the back-up is pushed", pushed);
    }

    /**
     * The pairs (BallPickerTest): backing up first lets ONE curve take all 4 (cost 96) where two stages cost 66. A
     * back-up before stage 1 counts as a stop, so it does not win on "fewer stages" alone: the 2-stage plan stays.
     */
    @Test
    public void aBackUpFirstNeverWinsOnFewerStagesAlone() {
        BallPicker.practice = true;
        Pose start = new Pose(115, 20, Math.PI / 2);
        List<FloorBall> pairs = new ArrayList<>(Arrays.asList(new FloorBall(105, 50), new FloorBall(105, 58),
                new FloorBall(128, 40), new FloorBall(128, 48)));
        BallPlan plan = BallPicker.plan(start, pairs, Alliance.BLUE, 4);
        BallPicker.BACKUP_OPTIONS_IN = new double[0];
        BallPlan none = BallPicker.plan(start, pairs, Alliance.BLUE, 4);
        System.out.println("Pairs: " + describe(plan) + " vs no back-ups " + describe(none));
        assertEquals(4, plan.covered().size());
        assertEquals(none.stageCount(), plan.stageCount());
        assertEquals(none.cost(), plan.cost(), 1e-9);
    }

    /**
     * The safety check (BallPicker.rest, what Replanner runs while driving) judges the whole plan against the same
     * balls exactly as the planner did: the same balls taken, nothing pushed.
     */
    private static void assertSafetyAgrees(String name, BallPlan plan, List<FloorBall> balls) {
        BallPicker.Rest rest = BallPicker.rest(plan, 0, 0, balls, Alliance.BLUE);
        assertTrue(name + ": the safety check sees a push of " + rest.bumped.size() + " ball(s)",
                rest.bumped.isEmpty());
        assertEquals(name + ": the safety check's takes", plan.covered().size(), rest.taken.size());
    }

    /** Every stage's curve walked at 400 points per segment: no ball still on the floor is pushed before it is taken. */
    private static void assertNoBrush(String name, BallPlan plan, List<FloorBall> balls) {
        List<FloorBall> floor = new ArrayList<>(balls);
        for (BallCurve c : plan.stages()) {
            for (int seg = 0; seg < c.segmentCount(); seg++) {
                for (int i = 0; i <= 400; i++) {
                    double u = i / 400.0;
                    double[] pt = c.point(seg, u);
                    double h = c.heading(seg, u);
                    for (int b = 0; b < floor.size(); b++) {
                        FloorBall ball = floor.get(b);
                        int cov = BallPicker.coverage(pt[0], pt[1], Math.cos(h), Math.sin(h), ball.x, ball.y);
                        assertTrue(String.format(Locale.US, "%s: ball (%.1f, %.1f) pushed at (%.2f, %.2f)", name,
                                ball.x, ball.y, pt[0], pt[1]), cov != BallPicker.HIT);
                        if (cov == BallPicker.COVERED) {
                            floor.remove(b--);
                        }
                    }
                }
            }
            for (FloorBall t : c.covered()) {
                for (int b = 0; b < floor.size(); b++) {
                    if (Math.hypot(floor.get(b).x - t.x, floor.get(b).y - t.y) < 1e-6) {
                        floor.remove(b--);
                    }
                }
            }
        }
    }

    /** Follow-up 1: the initial plan (4-argument plan()) never starts with a back-up; a mid-drive re-plan may. */
    @Test
    public void theInitialPlanNeverStartsWithABackUpButAReplanMay() {
        BallPicker.practice = true;
        int replanFirst = 0;
        for (double y : new double[] {30, 40}) {
            for (double r = 6; r <= 12; r += 1) {
                BallPicker.MIN_RADIUS_IN = r;
                List<FloorBall> balls = robotCase();
                BallPlan initial = BallPicker.plan(start(y), balls, Alliance.BLUE, 4);
                assertEquals(0, initial.stages().get(0).backup(), 0);
                BallPlan replan = BallPicker.plan(start(y), balls, Alliance.BLUE, 4, true, true);
                String name = String.format(Locale.US, "re-plan y %.0f, radius %.0f: %s", y, r, describe(replan));
                assertEquals(name, 4, replan.covered().size());
                assertSafetyAgrees(name, replan, balls);
                assertBackupsClear(name, replan, balls);
                replanFirst += replan.stages().get(0).backup() > 0 ? 1 : 0;
            }
        }
        // Every one of them takes 4 without a back-up first, so none backs up first (only for more balls).
        System.out.println("Re-plans that back up first: " + replanFirst + " of 14");
        // Two balls just past both front corners, 10 in apart: driving on or turning in place pushes one; only
        // backing away first can take them (a re-plan may; the initial plan may not).
        Pose close = new Pose(110, 30, Math.PI / 2);
        List<FloorBall> corners = new ArrayList<>(Arrays.asList(new FloorBall(105, 41.2), new FloorBall(115, 41.2)));
        BallPlan initial = BallPicker.plan(close, corners, Alliance.BLUE, 4);
        BallPlan replan = BallPicker.plan(close, corners, Alliance.BLUE, 4, true, true);
        System.out.println("Corner balls: initial " + describe(initial) + "; re-plan " + describe(replan));
        assertTrue(initial.isEmpty() || initial.stages().get(0).backup() == 0);
        assertTrue(replan.covered().size() > initial.covered().size());
        assertTrue("a re-plan may back up first", replan.stages().get(0).backup() > 0);
        assertSafetyAgrees("corner re-plan", replan, corners);
        // Random layouts: no initial plan ever backs up first.
        Random rnd = new Random(10);
        for (int t = 0; t < 60; t++) {
            List<FloorBall> balls = randomCluster(rnd);
            BallPlan plan = BallPicker.plan(start(30 + rnd.nextDouble() * 10), balls, Alliance.BLUE, 4);
            if (!plan.isEmpty()) {
                assertEquals(0, plan.stages().get(0).backup(), 0);
            }
        }
    }

    /**
     * 5-8 balls clustered in front of a robot at x 110 facing +y (practice tiles), no two overlapping (real balls: at
     * least a diameter apart, so merge() never joins two).
     */
    private static List<FloorBall> randomCluster(Random rnd) {
        int k = 5 + rnd.nextInt(4);
        double cx = 95 + rnd.nextDouble() * 30;
        double cy = 55 + rnd.nextDouble() * 30;
        List<FloorBall> balls = new ArrayList<>();
        while (balls.size() < k) {
            FloorBall b = new FloorBall(cx + rnd.nextGaussian() * 9, cy + rnd.nextGaussian() * 9);
            boolean overlaps = false;
            for (FloorBall o : balls) {
                overlaps |= Math.hypot(o.x - b.x, o.y - b.y) < 2 * BallGeometry.BALL_RADIUS_IN;
            }
            if (!overlaps) {
                balls.add(b);
            }
        }
        return balls;
    }

    /**
     * Follow-up 2: the y 40 / radius 7-8 case. Before, the planner sampled the last Bezier whole <= 1 in apart while
     * the safety check walked the cut piece re-split: stage 2 (after a back-up first) brushed (114.0, 59.2) with the
     * front bumper for ~0.55 in between the planner's samples, and the safety check flagged a bump on a plan the
     * planner had accepted. Now they agree, initial plan or re-plan.
     */
    @Test
    public void thePlannerNeverMakesAPlanTheSafetyCheckFlags() {
        BallPicker.practice = true;
        for (double r : new double[] {7, 8}) {
            BallPicker.MIN_RADIUS_IN = r;
            List<FloorBall> balls = robotCase();
            BallPlan initial = BallPicker.plan(start(40), balls, Alliance.BLUE, 4);
            BallPlan replan = BallPicker.plan(start(40), balls, Alliance.BLUE, 4, true, true);
            System.out.printf(Locale.US, "y 40, radius %.0f: initial %s; re-plan %s%n", r, describe(initial),
                    describe(replan));
            assertEquals(4, initial.covered().size());
            assertEquals(4, replan.covered().size());
            assertSafetyAgrees("initial, radius " + r, initial, balls);
            assertSafetyAgrees("re-plan, radius " + r, replan, balls);
            // The ~0.55 in brush itself: walked every ~0.05 in, no curve pushes a ball still on the floor.
            assertNoBrush("initial, radius " + r, initial, balls);
            assertNoBrush("re-plan, radius " + r, replan, balls);
        }
        // And over many layouts, both ways: whatever the planner accepts, the safety check accepts the same way.
        Random rnd = new Random(35817);
        int plans = 0;
        for (int t = 0; t < 120; t++) {
            BallPicker.MIN_RADIUS_IN = 6 + rnd.nextInt(7);
            List<FloorBall> balls = randomCluster(rnd);
            Pose s = new Pose(100 + rnd.nextDouble() * 20, 25 + rnd.nextDouble() * 20,
                    Math.PI / 2 + (rnd.nextDouble() - 0.5));
            for (boolean first : new boolean[] {false, true}) {
                BallPlan plan = BallPicker.plan(s, balls, Alliance.BLUE, 4, first, true);
                if (!plan.isEmpty()) {
                    plans++;
                    assertSafetyAgrees(String.format(Locale.US, "layout %d (%s), first back-up %s: %s", t, s, first,
                            describe(plan)), plan, balls);
                }
            }
        }
        System.out.println("Safety check agreed on " + plans + " plans");
    }

    @Test
    public void redMirrorsBlueWithTheBackUp() {
        BallPicker.practice = true;
        List<FloorBall> balls = robotCase();
        BallPlan blue = BallPicker.plan(start(30), balls, Alliance.BLUE, 4);
        List<FloorBall> red = new ArrayList<>();
        for (FloorBall b : balls) {
            red.add(new FloorBall(Field.SIZE_IN - b.x, Field.SIZE_IN - b.y));
        }
        BallPlan redPlan = BallPicker.plan(Field.rotate180(start(30)), red, Alliance.RED, 4);
        assertEquals(blue.stageCount(), redPlan.stageCount());
        for (int i = 0; i < blue.stageCount(); i++) {
            BallCurve b = blue.stages().get(i);
            BallCurve r = redPlan.stages().get(i);
            assertEquals(b.backup(), r.backup(), 1e-9);
            assertEquals(Field.SIZE_IN - b.backupStart().x(), r.backupStart().x(), 1e-6);
            assertEquals(Field.SIZE_IN - b.backupStart().y(), r.backupStart().y(), 1e-6);
        }
    }
}
