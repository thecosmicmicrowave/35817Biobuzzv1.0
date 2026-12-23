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

/**
 * The robot has no ball sensors, so the planner must count every ball the intake will really take: the balls the
 * curve sweeps through the opening, plus the GRAB ZONE wherever the robot stops with the intake running (each stage
 * end; and while it turns in place at a stage start): balls within the opening laterally and up to GRAB_AHEAD_IN
 * ahead of the front bumper.
 */
public class BallPickerGrabTest {

    private double[] saved;
    private int savedMax;
    private double[] savedFrame;
    private double[] savedObstacles;

    @Before
    public void setUp() {
        saved = new double[] {BallPicker.MIN_RADIUS_IN, BallPicker.END_PAST_IN, BallPicker.GRAB_AHEAD_IN,
                BallPicker.INTAKE_WIDTH_IN, BallPicker.EDGE_GRAB_IN};
        savedMax = BallPicker.MAX_BALLS;
        BallPicker.MIN_RADIUS_IN = 12;
        BallPicker.END_PAST_IN = 3;
        BallPicker.GRAB_AHEAD_IN = 6;
        BallPicker.INTAKE_WIDTH_IN = 12.75;
        BallPicker.EDGE_GRAB_IN = 0;
        BallPicker.MAX_BALLS = 4;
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
        BallPicker.MAX_BALLS = savedMax;
        Field.FRAME_MIN_X = savedFrame[0];
        Field.FRAME_MAX_X = savedFrame[1];
        Field.FRAME_MIN_Y = savedFrame[2];
        Field.FRAME_MAX_Y = savedFrame[3];
        FieldObstacles.restore(savedObstacles);
    }

    /** The grab zone, worked out here independently of BallPicker. */
    private static boolean grabbed(Pose robot, FloorBall b) {
        double tx = Math.cos(robot.heading());
        double ty = Math.sin(robot.heading());
        double dx = b.x - robot.x();
        double dy = b.y - robot.y();
        double forward = dx * tx + dy * ty;
        double lateral = Math.abs(-dx * ty + dy * tx);
        return forward > Field.ROBOT_FRONT_IN && forward <= Field.ROBOT_FRONT_IN + BallPicker.GRAB_AHEAD_IN
                && lateral <= BallPicker.openingHalfWidth();
    }

    private static boolean covers(Pose p, FloorBall b) {
        return BallPicker.coverage(p.x(), p.y(), Math.cos(p.heading()), Math.sin(p.heading()), b.x, b.y)
                == BallPicker.COVERED;
    }

    /**
     * Every ball the robot really takes driving the plan: each stage's turn in place (opening or grab zone at each of
     * 36 headings), its curve samples (opening), and its end pose (opening or grab zone).
     */
    static List<FloorBall> takenBy(BallPlan plan, List<FloorBall> seen) {
        List<FloorBall> left = new ArrayList<>(seen);
        List<FloorBall> taken = new ArrayList<>();
        for (BallCurve stage : plan.stages()) {
            if (stage.startTurn()) {
                Pose s = stage.start();
                double from = stage.robotHeading();
                double sweep = Math.atan2(Math.sin(s.heading() - from), Math.cos(s.heading() - from));
                for (int k = 0; k <= 36; k++) {
                    Pose p = new Pose(s.x(), s.y(), from + sweep * k / 36);
                    take(left, taken, p, true);
                }
            }
            for (Pose p : stage.samples()) {
                take(left, taken, p, false);
            }
            take(left, taken, stage.end(), true);
        }
        return taken;
    }

    private static void take(List<FloorBall> left, List<FloorBall> taken, Pose p, boolean grab) {
        for (int i = left.size() - 1; i >= 0; i--) {
            FloorBall b = left.get(i);
            if (covers(p, b) || (grab && grabbed(p, b))) {
                taken.add(b);
                left.remove(i);
            }
        }
    }

    private static boolean near(List<FloorBall> list, FloorBall b) {
        for (FloorBall c : list) {
            if (Math.hypot(c.x - b.x, c.y - b.y) < 1e-6) {
                return true;
            }
        }
        return false;
    }

    /** Everything the robot really takes is in the plan's count, and the count is within the hopper. */
    private static void assertCountsEveryTake(String name, BallPlan plan, List<FloorBall> seen, int maxBalls) {
        List<FloorBall> taken = takenBy(plan, seen);
        StringBuilder s = new StringBuilder();
        for (FloorBall b : taken) {
            s.append(String.format(Locale.US, " (%.1f, %.1f)%s", b.x, b.y, near(plan.covered(), b) ? "" : " UNCOUNTED"));
        }
        System.out.println(name + ": plan counts " + plan.covered().size() + " in " + plan.stageCount()
                + " stage(s), really takes " + taken.size() + ":" + s);
        assertTrue(name + ": takes " + taken.size() + " > " + maxBalls, taken.size() <= maxBalls);
        for (FloorBall b : taken) {
            assertTrue(name + ": takes (" + b.x + ", " + b.y + ") without counting it", near(plan.covered(), b));
        }
        assertTrue(name + ": counts " + plan.covered().size(), plan.covered().size() <= maxBalls);
    }

    private static final Pose START = new Pose(110, 30, Math.PI / 2);

    private static List<FloorBall> row(double... extra) {
        List<FloorBall> b = new ArrayList<>(Arrays.asList(new FloorBall(110, 45), new FloorBall(110, 53),
                new FloorBall(110, 61), new FloorBall(110, 69)));
        for (int i = 0; i < extra.length; i += 2) {
            b.add(new FloorBall(extra[i], extra[i + 1]));
        }
        return b;
    }

    @Test
    public void aFifthBallJustPastTheFourthIsNeverTakenWithRoomForFour() {
        // The robot report: four in a row, a fifth 3-5 in past the fourth inside the opening; room for 4.
        for (double gap : new double[] {3, 4, 5}) {
            List<FloorBall> seen = row(111, 69 + gap);
            BallPlan plan = BallPicker.plan(START, seen, Alliance.BLUE, 4);
            assertCountsEveryTake("gap " + gap, plan, seen, 4);
            assertTrue("gap " + gap + ": takes only " + plan.covered().size(), plan.covered().size() >= 3);
        }
    }

    @Test
    public void theRowFromFurtherBackNeitherTakesFiveNorDoublesBack() {
        // The same row from 21 in short of the first ball (the sim layout). Before the cusp check the planner took
        // the fifth by a chain up the row and back to a point behind its last aim: a reversal in place.
        Pose start = new Pose(110, 24, Math.PI / 2);
        List<FloorBall> seen = row(111, 73);
        BallPlan plan = BallPicker.plan(start, seen, Alliance.BLUE, 4);
        assertCountsEveryTake("row from y 24", plan, seen, 4);
        assertTrue("takes " + plan.covered().size(), plan.covered().size() >= 3);
        for (BallCurve stage : plan.stages()) {
            List<Pose> s = stage.samples();
            for (int i = 1; i < s.size(); i++) {
                double dh = Math.abs(Math.toDegrees(Math.atan2(Math.sin(s.get(i).heading() - s.get(i - 1).heading()),
                        Math.cos(s.get(i).heading() - s.get(i - 1).heading()))));
                assertTrue(String.format(Locale.US, "heading jumps %.0f deg at (%.1f, %.1f)", dh, s.get(i).x(),
                        s.get(i).y()), dh < 20);
            }
        }
    }

    @Test
    public void aBallEightInchesPastTheEndIsLeftAlone() {
        BallPlan plain = BallPicker.plan(START, row(), Alliance.BLUE, 4);
        // The run ends with the front bumper END_PAST_IN past the fourth ball: put one 8 in beyond the bumper.
        double bumperY = 69 + BallPicker.END_PAST_IN;
        List<FloorBall> seen = row(110, bumperY + 8);
        BallPlan plan = BallPicker.plan(START, seen, Alliance.BLUE, 4);
        assertCountsEveryTake("8 in past", plan, seen, 4);
        assertEquals(4, plan.covered().size());
        assertEquals(1, plan.stageCount());
        assertFalse(near(plan.covered(), seen.get(4)));
        assertEquals(plain.end().x(), plan.end().x(), 1e-9);
        assertEquals(plain.end().y(), plan.end().y(), 1e-9);
    }

    @Test
    public void theHopperHoldsWithTheGrabZoneAcrossStages() {
        Pose start = new Pose(115, 20, Math.PI / 2);
        List<FloorBall> base = new ArrayList<>(Arrays.asList(new FloorBall(105, 50), new FloorBall(105, 58),
                new FloorBall(128, 40), new FloorBall(128, 48)));
        BallPlan plain = BallPicker.plan(start, base, Alliance.BLUE, 4);
        assertEquals(2, plain.stageCount());
        // One more ball 2 in ahead of the front bumper at each stage's end.
        for (BallCurve stage : plain.stages()) {
            Pose e = stage.end();
            double ahead = Field.ROBOT_FRONT_IN + 2;
            List<FloorBall> seen = new ArrayList<>(base);
            seen.add(new FloorBall(e.x() + ahead * Math.cos(e.heading()), e.y() + ahead * Math.sin(e.heading())));
            for (int room = 1; room <= 4; room++) {
                BallPlan plan = BallPicker.plan(start, seen, Alliance.BLUE, room);
                assertCountsEveryTake("extra at a stage end, room " + room, plan, seen, room);
            }
        }
    }

    @Test
    public void aBallTheOpeningSweepsPastDuringATurnInPlaceIsCounted() {
        // Facing up the field, balls to the right: the plan turns in place first. A ball 40 deg right, 14 in from
        // the centre (4.3 in ahead of the bumper), is swept by the opening during that turn.
        Pose start = new Pose(105, 30, Math.PI / 2);
        List<FloorBall> seen = new ArrayList<>(Arrays.asList(new FloorBall(118, 31), new FloorBall(130, 34),
                new FloorBall(105 + 14 * Math.cos(Math.toRadians(50)), 30 + 14 * Math.sin(Math.toRadians(50)))));
        int turned = 0;
        for (int room = 1; room <= 3; room++) {
            BallPlan plan = BallPicker.plan(start, seen, Alliance.BLUE, room);
            assertCountsEveryTake("turn, room " + room, plan, seen, room);
            if (!plan.isEmpty() && plan.stages().get(0).startTurn()) {
                turned++;
            }
        }
        assertTrue("no plan turned in place first: the test checks nothing", turned > 0);
    }

    @Test
    public void withRoomForAllAPassThroughBeatsAGrabAtTheEnd() {
        // Room for 5: both ways take all five; the plan should run the fifth through the opening, not leave it to
        // the rollers in front of the stopped robot.
        BallPicker.MAX_BALLS = 5;
        List<FloorBall> seen = row(111, 73);
        BallPlan plan = BallPicker.plan(START, seen, Alliance.BLUE, 5);
        assertEquals(5, plan.covered().size());
        Pose end = plan.end();
        for (FloorBall b : seen) {
            assertFalse("ball (" + b.x + ", " + b.y + ") left in the grab zone at the end", grabbed(end, b));
        }
        assertTrue(plan.stages().get(plan.stageCount() - 1).grabbed().isEmpty());
    }

    /**
     * The robot report: the end point is right (the balls end up under the intake). The grab zone only chooses
     * between plans; each stage still ends with the front bumper END_PAST_IN past the farthest ball it takes through
     * the opening (grab-zone takes are ahead of the bumper on purpose and do not count here).
     */
    @Test
    public void eachStageStillEndsEndPastInPastItsLastBall() {
        Pose[] starts = {START, new Pose(115, 20, Math.PI / 2), new Pose(110, 24, Math.PI / 2),
                new Pose(110, 30, Math.PI / 2)};
        List<List<FloorBall>> layouts = new ArrayList<>();
        layouts.add(row());
        layouts.add(new ArrayList<>(Arrays.asList(new FloorBall(105, 50), new FloorBall(105, 58),
                new FloorBall(128, 40), new FloorBall(128, 48))));
        layouts.add(row(111, 73));
        layouts.add(new ArrayList<>(Arrays.asList(new FloorBall(106.5, 47), new FloorBall(113.8, 56),
                new FloorBall(106.2, 66), new FloorBall(113.5, 77))));
        for (int k = 0; k < starts.length; k++) {
            BallPlan plan = BallPicker.plan(starts[k], layouts.get(k), Alliance.BLUE, 4);
            assertFalse(plan.isEmpty());
            for (BallCurve stage : plan.stages()) {
                Pose e = stage.end();
                double farthest = -Double.MAX_VALUE;
                for (FloorBall b : stage.covered()) {
                    if (!near(stage.grabbed(), b)) {
                        farthest = Math.max(farthest, (b.x - e.x()) * Math.cos(e.heading())
                                + (b.y - e.y()) * Math.sin(e.heading()));
                    }
                }
                double past = Field.ROBOT_FRONT_IN - farthest;
                System.out.printf(Locale.US, "layout %d: stage ends with the bumper %.2f in past its last ball%n", k,
                        past);
                assertEquals("layout " + k, BallPicker.END_PAST_IN, past, 0.5);
            }
        }
    }

    @Test
    public void theGrabZoneRule() {
        Pose p = new Pose(100, 100, 0);
        double front = Field.ROBOT_FRONT_IN;
        assertTrue(BallPicker.inGrabZone(100, 100, 1, 0, 100 + front + 0.1, 100));
        assertTrue(BallPicker.inGrabZone(100, 100, 1, 0, 100 + front + 5.99, 100 + BallPicker.openingHalfWidth()
                - 0.01));
        assertFalse("in the intake already", BallPicker.inGrabZone(100, 100, 1, 0, 100 + front - 1, 100));
        assertFalse("too far", BallPicker.inGrabZone(100, 100, 1, 0, 100 + front + 6.1, 100));
        assertFalse("outside the opening", BallPicker.inGrabZone(100, 100, 1, 0, 100 + front + 2,
                100 + BallPicker.openingHalfWidth() + 0.1));
        assertTrue(grabbed(p, new FloorBall(100 + front + 3, 101)));
    }
}
