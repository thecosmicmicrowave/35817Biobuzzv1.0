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
import java.util.Collections;
import java.util.List;

/**
 * Nectar (red_nectar / blue_nectar) jams the intake: the planner treats it as an obstacle only. No pose of a plan
 * (curve samples, the start turn, back-ups, the end) may bring the footprint within NECTAR_RADIUS_IN +
 * NECTAR_MARGIN_IN of a nectar centre; where the robot stops or turns in place with the intake running, the footprint
 * reaches GRAB_AHEAD_IN further forward (the rollers' grab zone). Every test has a control: the same scene without
 * the nectar does go through that spot.
 */
public class BallPickerNectarTest {

    private double[] saved;
    private int savedMax;
    private double[] savedFrame;
    private double[] savedObstacles;
    private double[] savedOptions;
    private boolean savedPractice;

    @Before
    public void setUp() {
        saved = new double[] {BallPicker.MIN_RADIUS_IN, BallPicker.END_PAST_IN, BallPicker.GRAB_AHEAD_IN,
                BallPicker.INTAKE_WIDTH_IN, BallPicker.EDGE_GRAB_IN, BallPicker.MERGE_IN, BallPicker.BACKUP_COST_IN,
                BallPicker.NECTAR_MARGIN_IN, BallGeometry.NECTAR_RADIUS_IN, BallPicker.START_TURN_DEG};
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
        BallPicker.NECTAR_MARGIN_IN = 2.0;
        BallGeometry.NECTAR_RADIUS_IN = 1.8;
        BallPicker.START_TURN_DEG = 45;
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
        BallPicker.NECTAR_MARGIN_IN = saved[7];
        BallGeometry.NECTAR_RADIUS_IN = saved[8];
        BallPicker.START_TURN_DEG = saved[9];
        BallPicker.BACKUP_OPTIONS_IN = savedOptions;
        BallPicker.MAX_BALLS = savedMax;
        BallPicker.practice = savedPractice;
        Field.FRAME_MIN_X = savedFrame[0];
        Field.FRAME_MAX_X = savedFrame[1];
        Field.FRAME_MIN_Y = savedFrame[2];
        Field.FRAME_MAX_Y = savedFrame[3];
        FieldObstacles.restore(savedObstacles);
    }

    private static List<FloorBall> list(FloorBall... b) {
        return new ArrayList<>(Arrays.asList(b));
    }

    private static final List<FloorBall> NONE = Collections.emptyList();

    // ---- An independent clearance check (its own circle-vs-rectangle maths, not the planner's). ----

    private static double clearance() {
        return BallGeometry.NECTAR_RADIUS_IN + BallPicker.NECTAR_MARGIN_IN;
    }

    /** Distance from the nectar centre to the robot rectangle (front reaching `front` in ahead of the centre). */
    private static double gap(double x, double y, double h, double front, FloorBall n) {
        double dx = n.x - x;
        double dy = n.y - y;
        double f = dx * Math.cos(h) + dy * Math.sin(h);
        double l = -dx * Math.sin(h) + dy * Math.cos(h);
        double ex = f > front ? f - front : (f < -Field.ROBOT_BACK_IN ? -Field.ROBOT_BACK_IN - f : 0);
        double ey = Math.max(0, Math.abs(l) - Field.ROBOT_SIDE_IN);
        return Math.hypot(ex, ey);
    }

    /** The first pose of the plan (back-ups, start-turn sweep, curve samples, stops) too close to a nectar, or "". */
    private static String touch(BallPlan plan, List<FloorBall> nectar) {
        double c = clearance();
        double grabFront = Field.ROBOT_FRONT_IN + BallPicker.GRAB_AHEAD_IN;
        for (int k = 0; k < plan.stageCount(); k++) {
            BallCurve s = plan.stages().get(k);
            for (FloorBall n : nectar) {
                for (Pose p : s.backupSamples()) {
                    if (gap(p.x(), p.y(), p.heading(), Field.ROBOT_FRONT_IN, n) < c) {
                        return "stage " + k + " back-up at " + p;
                    }
                }
                if (s.startTurn()) {
                    double h0 = s.robotHeading();
                    double sweep = Math.atan2(Math.sin(s.start().heading() - h0), Math.cos(s.start().heading() - h0));
                    for (int i = 0; i <= 200; i++) {
                        double h = h0 + sweep * i / 200;
                        if (gap(s.start().x(), s.start().y(), h, grabFront, n) < c) {
                            return "stage " + k + " start turn at " + Math.toDegrees(h) + " deg";
                        }
                    }
                }
                for (Pose p : s.samples()) {
                    if (gap(p.x(), p.y(), p.heading(), Field.ROBOT_FRONT_IN, n) < c) {
                        return "stage " + k + " curve at " + p;
                    }
                }
                Pose e = s.end();
                if (gap(e.x(), e.y(), e.heading(), grabFront, n) < c) {
                    return "stage " + k + " stop at " + e;
                }
            }
        }
        return "";
    }

    private static boolean takes(BallPlan plan, FloorBall b) {
        for (FloorBall c : plan.covered()) {
            if (Math.hypot(c.x - b.x, c.y - b.y) < 1e-6) {
                return true;
            }
        }
        return false;
    }

    private static FloorBall rot(FloorBall b) {
        return new FloorBall(Field.SIZE_IN - b.x, Field.SIZE_IN - b.y);
    }

    // ---- The footprint check itself. ----

    @Test
    public void theClearanceIsToTheFootprintRectangleNotItsBoundingCircleOrBox() {
        Pose at = new Pose(110, 40, 0);
        // Diagonally off the front-left corner: 3 in out each way is 4.24 in from the corner (clear of 3.8), though
        // it is inside the rectangle grown by 3.8 on every side.
        FloorBall diag = new FloorBall(110 + Field.ROBOT_FRONT_IN + 3, 40 + Field.ROBOT_SIDE_IN + 3);
        assertTrue(BallPicker.nectarClear(at.x(), at.y(), at.heading(), Field.ROBOT_FRONT_IN, list(diag)));
        FloorBall closer = new FloorBall(110 + Field.ROBOT_FRONT_IN + 2.5, 40 + Field.ROBOT_SIDE_IN + 2.5);
        assertFalse(BallPicker.nectarClear(at.x(), at.y(), at.heading(), Field.ROBOT_FRONT_IN, list(closer)));
        // Straight off the side: 3.7 in out is too close, 3.9 in is clear.
        assertFalse(BallPicker.nectarClear(110, 40, 0, Field.ROBOT_FRONT_IN,
                list(new FloorBall(110, 40 + Field.ROBOT_SIDE_IN + 3.7))));
        assertTrue(BallPicker.nectarClear(110, 40, 0, Field.ROBOT_FRONT_IN,
                list(new FloorBall(110, 40 + Field.ROBOT_SIDE_IN + 3.9))));
        // Behind, and inside.
        assertFalse(BallPicker.nectarClear(110, 40, 0, Field.ROBOT_FRONT_IN,
                list(new FloorBall(110 - Field.ROBOT_BACK_IN - 3, 40))));
        assertFalse(BallPicker.nectarClear(110, 40, 0, Field.ROBOT_FRONT_IN, list(new FloorBall(112, 41))));
        assertTrue(BallPicker.nectarClear(110, 40, 0, Field.ROBOT_FRONT_IN, NONE));
    }

    // ---- Plans. ----

    @Test
    public void aNectarOnTheStraightLineToAPollenIsNeverTouched() {
        Pose start = new Pose(110, 30, Math.PI / 2);
        FloorBall pollen = new FloorBall(110, 62);
        FloorBall nectar = new FloorBall(110, 46);
        BallPlan control = BallPicker.plan(start, list(pollen), NONE, Alliance.BLUE, 4);
        assertTrue("control takes the pollen", takes(control, pollen));
        assertFalse("control drives through the nectar spot", touch(control, list(nectar)).isEmpty());

        BallPlan plan = BallPicker.plan(start, list(pollen), list(nectar), Alliance.BLUE, 4);
        assertEquals(touch(plan, list(nectar)), "", touch(plan, list(nectar)));
    }

    @Test
    public void aNectarBetweenTwoPollenStillLetsThePlanTakeTheNearOne() {
        // The control chain takes the near pollen, then curves on to the far one over the nectar: with the nectar
        // seen, the plan takes what it can without contact (the near one), and stops clear of it.
        Pose start = new Pose(115, 24, Math.PI / 2);
        FloorBall near = new FloorBall(103, 46);
        FloorBall far = new FloorBall(112, 72);
        FloorBall nectar = new FloorBall(107.5, 59);
        BallPlan control = BallPicker.plan(start, list(near, far), NONE, Alliance.BLUE, 4);
        assertEquals(2, control.covered().size());
        assertFalse("control: " + control.aims(), touch(control, list(nectar)).isEmpty());
        BallPlan plan = BallPicker.plan(start, list(near, far), list(nectar), Alliance.BLUE, 4);
        assertEquals(touch(plan, list(nectar)), "", touch(plan, list(nectar)));
        assertTrue("still takes the near one", takes(plan, near));
    }

    @Test
    public void aPollenRightBesideANectarIsSkippedAndSaysWhy() {
        Pose start = new Pose(110, 30, Math.PI / 2);
        FloorBall pollen = new FloorBall(110, 56);
        FloorBall other = new FloorBall(126, 70);
        // Touching-ish: centres 3.4 in apart (radii 1.4 + 1.8 = 3.2).
        FloorBall nectar = new FloorBall(113.4, 56);
        BallPlan control = BallPicker.plan(start, list(pollen, other), NONE, Alliance.BLUE, 4);
        assertTrue(takes(control, pollen));

        BallPlan plan = BallPicker.plan(start, list(pollen, other), list(nectar), Alliance.BLUE, 4);
        assertEquals(touch(plan, list(nectar)), "", touch(plan, list(nectar)));
        assertFalse("the pollen cannot be taken without touching the nectar", takes(plan, pollen));
        List<String> why = BallPicker.whyNot(start, list(pollen, other), list(nectar), Alliance.BLUE, 4,
                plan.covered());
        assertEquals(BallPicker.WHY_NECTAR, why.get(0));
    }

    @Test
    public void aNectarInTheStartTurnSweepBlocksThatTurn() {
        // Facing up, the pollen 90 deg to the right: the robot must turn in place first. The nectar is off the
        // footprint (and its grab zone) at both the start and the end heading and beside the whole run, but the
        // grab zone sweeps over it half-way through the turn.
        Pose start = new Pose(105, 40, Math.PI / 2);
        FloorBall pollen = new FloorBall(128, 40);
        FloorBall nectar = new FloorBall(118, 53);
        BallPlan control = BallPicker.plan(start, list(pollen), NONE, Alliance.BLUE, 4);
        assertTrue(takes(control, pollen));
        assertTrue(control.stages().get(0).startTurn());
        assertTrue("control turns over the nectar", touch(control, list(nectar)).startsWith("stage 0 start turn"));
        double grabFront = Field.ROBOT_FRONT_IN + BallPicker.GRAB_AHEAD_IN;
        assertTrue("clear at the start heading",
                BallPicker.nectarClear(105, 40, Math.PI / 2, grabFront, list(nectar)));
        assertTrue("clear at the end heading", BallPicker.nectarClear(105, 40, 0, grabFront, list(nectar)));

        BallPlan plan = BallPicker.plan(start, list(pollen), list(nectar), Alliance.BLUE, 4);
        assertEquals(touch(plan, list(nectar)), "", touch(plan, list(nectar)));
        assertFalse(takes(plan, pollen));
    }

    @Test
    public void aNectarJustPastWhereTheRunStopsIsOutOfTheGrabZone() {
        // The run stops with the front bumper END_PAST_IN past the pollen: a nectar 5 in ahead of the bumper there is
        // off the footprint but in the rollers' reach.
        Pose start = new Pose(110, 30, Math.PI / 2);
        FloorBall pollen = new FloorBall(110, 60);
        BallPlan control = BallPicker.plan(start, list(pollen), NONE, Alliance.BLUE, 4);
        assertTrue(takes(control, pollen));
        Pose end = control.stages().get(0).end();
        FloorBall nectar = new FloorBall(end.x(), end.y() + Field.ROBOT_FRONT_IN + 5);
        assertTrue("off the footprint", BallPicker.nectarClear(end.x(), end.y(), end.heading(), Field.ROBOT_FRONT_IN,
                list(nectar)));
        assertTrue(touch(control, list(nectar)).startsWith("stage 0 stop"));

        BallPlan plan = BallPicker.plan(start, list(pollen), list(nectar), Alliance.BLUE, 4);
        assertEquals(touch(plan, list(nectar)), "", touch(plan, list(nectar)));
    }

    @Test
    public void aBackUpThatWouldReachANectarIsNotClear() {
        Pose from = new Pose(110, 40, Math.PI / 2);
        // 3 in behind the back bumper where a 12 in back-up ends.
        FloorBall nectar = new FloorBall(110, 40 - 12 - Field.ROBOT_BACK_IN - 3);
        assertTrue("control", BallPicker.backupClear(from, 12, NONE, NONE));
        assertFalse(BallPicker.backupClear(from, 12, NONE, list(nectar)));
        assertTrue("a 6 in back-up stays clear", BallPicker.backupClear(from, 6, NONE, list(nectar)));
    }

    @Test
    public void aPlanWithABackUpAvoidsANectarBehindIt() {
        BallPicker.practice = true;
        Pose start = new Pose(110, 30, Math.PI / 2);
        List<FloorBall> pollen = BallPickerBackupTest.robotCase();
        BallPlan control = BallPicker.plan(start, pollen, NONE, Alliance.BLUE, 4);
        BallCurve backed = null;
        for (BallCurve s : control.stages()) {
            if (s.backup() > 0) {
                backed = s;
            }
        }
        assertTrue("the control plan backs up", backed != null);
        Pose b = backed.backupEnd();
        // Just behind the back bumper where the back-up ends.
        FloorBall nectar = new FloorBall(b.x() - Math.cos(b.heading()) * (Field.ROBOT_BACK_IN + 2.5),
                b.y() - Math.sin(b.heading()) * (Field.ROBOT_BACK_IN + 2.5));
        assertFalse(touch(control, list(nectar)).isEmpty());

        BallPlan plan = BallPicker.plan(start, pollen, list(nectar), Alliance.BLUE, 4);
        assertEquals(touch(plan, list(nectar)), "", touch(plan, list(nectar)));
    }

    @Test
    public void redIsBlueMirrored() {
        Pose blue = new Pose(110, 30, Math.PI / 2);
        FloorBall pollen = new FloorBall(110, 56);
        FloorBall other = new FloorBall(126, 70);
        FloorBall nectar = new FloorBall(113.4, 56);
        BallPlan b = BallPicker.plan(blue, list(pollen, other), list(nectar), Alliance.BLUE, 4);

        Pose red = Field.rotate180(blue);
        BallPlan r = BallPicker.plan(red, list(rot(pollen), rot(other)), list(rot(nectar)), Alliance.RED, 4);
        assertEquals(b.covered().size(), r.covered().size());
        assertEquals(touch(r, list(rot(nectar))), "", touch(r, list(rot(nectar))));
        assertFalse(takes(r, rot(pollen)));
        BallPlan redControl = BallPicker.plan(red, list(rot(pollen), rot(other)), NONE, Alliance.RED, 4);
        assertTrue(takes(redControl, rot(pollen)));
        assertEquals(BallPicker.WHY_NECTAR, BallPicker.whyNot(red, list(rot(pollen), rot(other)),
                list(rot(nectar)), Alliance.RED, 4, r.covered()).get(0));
    }

    @Test
    public void aNectarOnTheOtherHalfCountsToo() {
        // Driving along our side of the centre line: a nectar just over it is still an obstacle.
        Pose start = new Pose(80, 10, Math.PI / 2);
        FloorBall pollen = new FloorBall(80, 32);
        FloorBall nectar = new FloorBall(70, 20);
        assertFalse(BallPicker.ballOnOurHalf(Alliance.BLUE, nectar.x));
        BallPlan control = BallPicker.plan(start, list(pollen), NONE, Alliance.BLUE, 4);
        assertTrue(takes(control, pollen));
        assertFalse(touch(control, list(nectar)).isEmpty());
        BallPlan plan = BallPicker.plan(start, list(pollen), list(nectar), Alliance.BLUE, 4);
        assertEquals(touch(plan, list(nectar)), "", touch(plan, list(nectar)));
    }

    @Test
    public void theRestOfAPlanReportsANectarOnItsRoute() {
        Pose start = new Pose(110, 30, Math.PI / 2);
        FloorBall pollen = new FloorBall(110, 62);
        BallPlan plan = BallPicker.plan(start, list(pollen), NONE, Alliance.BLUE, 4);
        assertTrue(BallPicker.rest(plan, 0, 0, false, list(pollen), NONE, Alliance.BLUE).nectar.isEmpty());
        FloorBall nectar = new FloorBall(111, 41);
        BallPicker.Rest rest = BallPicker.rest(plan, 0, 0, false, list(pollen), list(nectar), Alliance.BLUE);
        assertEquals(1, rest.nectar.size());
        // Already past it: the rest from the end does not reach it.
        int last = plan.stages().get(0).samples().size() - 1;
        assertTrue(BallPicker.rest(plan, 0, last, false, list(pollen), list(nectar), Alliance.BLUE).nectar.isEmpty());
    }

    @Test
    public void withoutNectarThePlanIsUnchanged() {
        Pose start = new Pose(115, 20, Math.PI / 2);
        List<FloorBall> seen = list(new FloorBall(105, 50), new FloorBall(105, 58), new FloorBall(128, 40),
                new FloorBall(128, 48), new FloorBall(60, 30));
        BallPlan a = BallPicker.plan(start, seen, Alliance.BLUE, 4);
        BallPlan b = BallPicker.plan(start, seen, NONE, Alliance.BLUE, 4);
        assertEquals(a.covered().size(), b.covered().size());
        assertEquals(a.cost(), b.cost(), 1e-9);
        assertEquals(a.samples().size(), b.samples().size());
    }
}
