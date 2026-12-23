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
import java.util.Locale;

public class BallPickerTest {

    private static final double EPS = 1e-6;
    private double[] saved;
    private int savedMax;
    private double[] savedFrame;
    private double[] savedObstacles;

    @Before
    public void setUp() {
        saved = new double[] {BallPicker.MERGE_IN, BallPicker.HALF_MARGIN_IN, BallPicker.WALL_MARGIN_IN,
                BallPicker.END_PAST_IN, BallPicker.START_TURN_DEG, BallPicker.HANDLE,
                BallPicker.TURN_COST_IN_PER_RAD, BallPicker.MIN_RADIUS_IN, BallPicker.INTAKE_WIDTH_IN,
                BallPicker.EDGE_GRAB_IN};
        savedMax = BallPicker.MAX_BALLS;
        // The shipped value (Fix 9: was 3, which merged touching balls).
        BallPicker.MERGE_IN = 2;
        BallPicker.HALF_MARGIN_IN = 2;
        BallPicker.WALL_MARGIN_IN = 1;
        BallPicker.END_PAST_IN = 3;
        BallPicker.START_TURN_DEG = 45;
        BallPicker.HANDLE = 0.35;
        BallPicker.TURN_COST_IN_PER_RAD = 12;
        BallPicker.MIN_RADIUS_IN = 8;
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
        BallPicker.MERGE_IN = saved[0];
        BallPicker.HALF_MARGIN_IN = saved[1];
        BallPicker.WALL_MARGIN_IN = saved[2];
        BallPicker.END_PAST_IN = saved[3];
        BallPicker.START_TURN_DEG = saved[4];
        BallPicker.HANDLE = saved[5];
        BallPicker.TURN_COST_IN_PER_RAD = saved[6];
        BallPicker.MIN_RADIUS_IN = saved[7];
        BallPicker.INTAKE_WIDTH_IN = saved[8];
        BallPicker.EDGE_GRAB_IN = saved[9];
        BallPicker.boundPruning = true;
        BallPicker.MAX_BALLS = savedMax;
        Field.FRAME_MIN_X = savedFrame[0];
        Field.FRAME_MAX_X = savedFrame[1];
        Field.FRAME_MIN_Y = savedFrame[2];
        Field.FRAME_MAX_Y = savedFrame[3];
        FieldObstacles.restore(savedObstacles);
    }

    private static FloorBall ball(double x, double y) {
        return new FloorBall(x, y);
    }

    private static List<FloorBall> balls(FloorBall... balls) {
        return Arrays.asList(balls);
    }

    private static double angleDeg(double a, double b) {
        return Math.abs(Math.toDegrees(Math.atan2(Math.sin(a - b), Math.cos(a - b))));
    }

    /** The planner's per-sample rule, for blue. */
    private static boolean fitsBlue(double x, double y, double heading) {
        return x >= Field.SIZE_IN / 2 && Field.insideWalls(x, y, heading, BallPicker.WALL_MARGIN_IN)
                && Field.clearOfFrame(x, y, heading, 0);
    }

    private static void assertEverySampleFits(BallCurve curve) {
        assertFalse(curve.isEmpty());
        for (Pose p : curve.samples()) {
            assertTrue(String.format(Locale.US, "sample (%.2f, %.2f, %.1f deg) does not fit", p.x(), p.y(),
                    Math.toDegrees(p.heading())), fitsBlue(p.x(), p.y(), p.heading()));
        }
    }

    /** The plan takes exactly these balls (the aims may be heading-line points rather than the centres). */
    private static void assertCovers(BallCurve curve, FloorBall... expected) {
        List<FloorBall> got = curve.covered();
        assertEquals(expected.length, got.size());
        for (int i = 0; i < expected.length; i++) {
            assertEquals(expected[i].x, got.get(i).x, EPS);
            assertEquals(expected[i].y, got.get(i).y, EPS);
        }
    }

    private static void assertBallsAt(BallCurve curve, FloorBall... expected) {
        List<Pose> got = curve.aims();
        assertEquals(expected.length, got.size());
        for (int i = 0; i < expected.length; i++) {
            assertEquals(expected[i].x, got.get(i).x(), EPS);
            assertEquals(expected[i].y, got.get(i).y(), EPS);
        }
    }

    @Test
    public void closeBallsMergeIntoTheirAverage() {
        List<FloorBall> merged = BallPicker.merge(Arrays.asList(ball(100, 30), ball(101, 31), ball(120, 30)));
        assertEquals(2, merged.size());
        assertEquals(100.5, merged.get(0).x, EPS);
        assertEquals(30.5, merged.get(0).y, EPS);
        assertEquals(120, merged.get(1).x, EPS);
    }

    @Test
    public void ourHalfKeepsTheMarginFromTheCentreLine() {
        double mid = Field.SIZE_IN / 2;
        assertTrue(BallPicker.ballOnOurHalf(Alliance.BLUE, mid + 2.5));
        assertFalse(BallPicker.ballOnOurHalf(Alliance.BLUE, mid + 1.5));
        assertFalse(BallPicker.ballOnOurHalf(Alliance.BLUE, mid - 10));
        assertTrue(BallPicker.ballOnOurHalf(Alliance.RED, mid - 2.5));
        assertFalse(BallPicker.ballOnOurHalf(Alliance.RED, mid + 10));
    }

    // ---- curve shape ----

    @Test
    public void theCurvePassesThroughEveryAimAndEndsAtTheLast() {
        Pose start = new Pose(110, 30, 0);
        List<FloorBall> ordered = balls(ball(125, 25), ball(132, 40), ball(120, 50));
        BallCurve curve = BallPicker.curve(start, ordered);
        assertEquals(3, curve.aimCount());
        assertEquals(3, curve.segmentCount());
        double[] p0 = curve.point(0, 0);
        assertEquals(110, p0[0], 1e-9);
        assertEquals(30, p0[1], 1e-9);
        for (int i = 0; i < ordered.size(); i++) {
            double[] end = curve.point(i, 1);
            assertEquals(ordered.get(i).x, end[0], 1e-9);
            assertEquals(ordered.get(i).y, end[1], 1e-9);
            if (i + 1 < ordered.size()) {
                double[] next = curve.point(i + 1, 0);
                assertEquals(ordered.get(i).x, next[0], 1e-9);
                assertEquals(ordered.get(i).y, next[1], 1e-9);
            }
        }
        assertBallsAt(curve, ordered.toArray(new FloorBall[0]));
        // Unchecked (nothing covered): the curve ends at the last aim, along the chord into it.
        Pose last = curve.aims().get(2);
        Pose end = curve.end();
        assertEquals(0, Math.hypot(end.x() - last.x(), end.y() - last.y()), 1e-9);
        assertEquals(0, angleDeg(end.heading(), Math.atan2(50 - 40, 120 - 132)), 1e-6);
    }

    @Test
    public void theCurveIsSmoothAtEveryJoint() {
        Pose start = new Pose(110, 30, 0);
        BallCurve curve = BallPicker.curve(start, balls(ball(125, 25), ball(132, 40), ball(120, 50)));
        for (int seg = 1; seg < curve.segmentCount(); seg++) {
            double before = curve.heading(seg - 1, 1 - 1e-6);
            double after = curve.heading(seg, 1e-6);
            assertTrue("joint " + seg + " turns " + angleDeg(before, after) + " deg", angleDeg(before, after) < 1);
        }
        // Interior tangent = direction from the previous point to the next one.
        assertEquals(0, angleDeg(curve.aims().get(0).heading(), Math.atan2(40 - 30, 132 - 110)), 1e-6);
        assertEquals(0, angleDeg(curve.aims().get(1).heading(), Math.atan2(50 - 25, 120 - 125)), 1e-6);
    }

    @Test
    public void samplesAreAtMostOneInchApart() {
        BallCurve curve = BallPicker.curve(new Pose(110, 30, 0), balls(ball(125, 25), ball(132, 40), ball(120, 50)));
        List<Pose> samples = curve.samples();
        assertTrue(samples.size() > 40);
        for (int i = 1; i < samples.size(); i++) {
            double gap = Math.hypot(samples.get(i).x() - samples.get(i - 1).x(),
                    samples.get(i).y() - samples.get(i - 1).y());
            assertTrue("gap " + gap, gap <= BallPicker.SAMPLE_IN + 1e-9);
        }
    }

    @Test
    public void theStartTangentIsTheRobotHeadingWhenTheFirstBallIsWithinStartTurnDeg() {
        // Bearing 26.6 deg: no turn in place, the curve leaves along the robot's heading.
        BallCurve gentle = BallPicker.curve(new Pose(110, 30, 0), balls(ball(130, 40)));
        assertFalse(gentle.startTurn());
        assertEquals(0, angleDeg(gentle.heading(0, 0), 0), 1e-6);
        assertEquals(0, angleDeg(gentle.start().heading(), 0), 1e-6);
        // Bearing 76 deg: turn in place to face the ball, then leave straight at it.
        BallCurve sharp = BallPicker.curve(new Pose(110, 30, 0), balls(ball(115, 50)));
        assertTrue(sharp.startTurn());
        double facing = Math.atan2(20, 5);
        assertEquals(0, angleDeg(sharp.heading(0, 0), facing), 1e-6);
        assertEquals(0, angleDeg(sharp.start().heading(), facing), 1e-6);
        assertEquals(0, angleDeg(sharp.robotHeading(), 0), 1e-6);
    }

    // ---- scoring ----

    @Test
    public void aDoublingBackOrderIsRejectedAndThePlannerPicksTheForwardOne() {
        // Fix 7: this test used A and B mirrored through the robot centre. Both orders there drive to the first ball
        // and reverse in place through the robot (a cusp: collinear controls, which the curvature test reads as
        // straight), so its "sharp" order was never drivable; the cusp check now rejects both. Now: two balls ahead
        // in a column. Near one first is a straight run; far one first must double back (a cusp): rejected.
        FloorBall a = ball(110, 44);
        FloorBall b = ball(110, 60);
        Pose start = new Pose(110, 30, Math.toRadians(90));
        double forward = BallPicker.cost(start, balls(a, b), Alliance.BLUE);
        double back = BallPicker.cost(start, balls(b, a), Alliance.BLUE);
        assertTrue("forward " + forward, forward < Double.POSITIVE_INFINITY);
        assertEquals(Double.POSITIVE_INFINITY, back, 0);
        BallCurve chosen = BallPicker.route(start, balls(b, a), Alliance.BLUE, 2);
        assertEquals(2, chosen.covered().size());
    }

    @Test
    public void theRouteBeatsEveryAimSequence() {
        // Brute force over every sequence of up to 3 aims (ball centres and the side-by-side midpoint): none covers
        // more balls, and none covering as many is cheaper.
        Pose start = new Pose(110, 30, Math.PI / 2);
        List<FloorBall> balls = balls(ball(104, 48), ball(120, 52), ball(124, 60), ball(108, 72));
        BallCurve best = BallPicker.route(start, balls, Alliance.BLUE, 3);
        assertFalse(best.isEmpty());
        assertEverySampleFits(best);
        assertNoBumps(best, balls);
        List<FloorBall> aims = new ArrayList<>(balls);
        aims.add(ball(122, 56));
        int checked = 0;
        for (List<FloorBall> seq : sequences(aims, 3)) {
            BallCurve c = BallPicker.check(start, seq, balls, Alliance.BLUE, 3);
            if (c.isEmpty() || c.cost() == Double.POSITIVE_INFINITY) {
                continue;
            }
            checked++;
            int n = c.covered().size();
            assertTrue("a sequence covers more: " + n, n <= best.covered().size());
            if (n == best.covered().size()) {
                assertTrue("a sequence is cheaper: " + c.cost() + " < " + best.cost(), best.cost() <= c.cost() + EPS);
            }
        }
        assertTrue(checked > 3);
    }

    /** Every sequence of 1..most distinct items. */
    private static List<List<FloorBall>> sequences(List<FloorBall> items, int most) {
        List<List<FloorBall>> out = new ArrayList<>();
        grow(items, most, new ArrayList<FloorBall>(), out);
        return out;
    }

    private static void grow(List<FloorBall> items, int most, List<FloorBall> seq, List<List<FloorBall>> out) {
        if (!seq.isEmpty()) {
            out.add(new ArrayList<>(seq));
        }
        if (seq.size() == most) {
            return;
        }
        for (FloorBall b : items) {
            if (!seq.contains(b)) {
                seq.add(b);
                grow(items, most, seq, out);
                seq.remove(seq.size() - 1);
            }
        }
    }

    // ---- safety ----

    @Test
    public void anOrderWhoseCurveSwingsIntoAWallIsRejected() {
        // Down to a ball by the right wall, then back up: the hairpin swings into the right wall.
        assertBulgingOrderIsRejected(new Pose(125, 95, Math.toRadians(313)), balls(ball(124, 36), ball(109, 100)));
    }

    /**
     * Every ball centre, and the straight legs between them (heading along each leg), fit; the curve for this order
     * leaves the safe area. The planner must reject it and take another order or fewer balls.
     */
    private static void assertBulgingOrderIsRejected(Pose start, List<FloorBall> bad) {
        assertTrue("straight legs should fit", straightLegsFit(start, bad));
        BallCurve curve = BallPicker.curve(start, bad);
        assertFalse(curve.startTurn());
        boolean outside = false;
        for (Pose p : curve.samples()) {
            outside |= !fitsBlue(p.x(), p.y(), p.heading());
        }
        assertTrue("the curve should leave the safe area", outside);
        assertEquals(Double.POSITIVE_INFINITY, BallPicker.cost(start, bad, Alliance.BLUE), 0);
        BallCurve chosen = BallPicker.route(start, bad, Alliance.BLUE, bad.size());
        assertEverySampleFits(chosen);
        // Another order or fewer balls (with MIN_RADIUS_IN the reversed order is a hairpin too).
        boolean same = chosen.aimCount() == bad.size();
        for (int i = 0; same && i < bad.size(); i++) {
            same = Math.abs(chosen.aims().get(i).x() - bad.get(i).x) < EPS
                    && Math.abs(chosen.aims().get(i).y() - bad.get(i).y) < EPS;
        }
        assertFalse("the planner chose the bulging order", same);
    }

    /** Straight legs P0 -> P1 -> ... -> Pn (heading along each leg) fit, sampled every half inch. */
    private static boolean straightLegsFit(Pose start, List<FloorBall> ordered) {
        double x = start.x();
        double y = start.y();
        for (FloorBall b : ordered) {
            double h = Math.atan2(b.y - y, b.x - x);
            double d = Math.hypot(b.x - x, b.y - y);
            int steps = (int) Math.ceil(d / 0.5);
            for (int s = 0; s <= steps; s++) {
                double t = (double) s / steps;
                if (!fitsBlue(x + (b.x - x) * t, y + (b.y - y) * t, h)) {
                    return false;
                }
            }
            x = b.x;
            y = b.y;
        }
        return true;
    }

    @Test
    public void ballsOnTheOtherHalfAreNeverPicked() {
        Pose start = new Pose(110, 30, 0);
        BallCurve route = BallPicker.route(start, balls(ball(40, 30), ball(122, 29)), Alliance.BLUE, 4);
        assertCovers(route, ball(122, 29));
    }

    @Test
    public void aBallAgainstTheWallThatTheRobotCannotReachIsDropped() {
        Pose start = new Pose(110, 30, 0);
        // The robot centre over this ball puts the footprint through the right wall at any heading.
        assertTrue(BallPicker.route(start, balls(ball(140.5, 1)), Alliance.BLUE, 4).isEmpty());
        assertTrue(BallPicker.route(start, balls(ball(136, 60)), Alliance.BLUE, 4).isEmpty());
    }

    @Test
    public void aBallNearTheWallThatIsReachableIsPicked() {
        // Driving along the bottom wall: the footprint passes about 2.3 in above it.
        Pose start = new Pose(100, 14, 0);
        BallCurve route = BallPicker.route(start, balls(ball(118, 12)), Alliance.BLUE, 4);
        assertCovers(route, ball(118, 12));
        assertEverySampleFits(route);
    }

    @Test
    public void aTurnInPlaceThatSweepsThroughAWallIsRejected() {
        // Ball straight behind: the 180 deg start turn passes 45 deg, where the footprint reaches 10.5 in below the
        // centre. At y = 10 that is through the wall, though both ends of the turn fit.
        assertTrue(BallPicker.route(new Pose(110, 10, 0), balls(ball(90, 10)), Alliance.BLUE, 4).isEmpty());
        // The same turn 4 in further from the wall clears.
        BallCurve clear = BallPicker.route(new Pose(110, 14, 0), balls(ball(90, 14)), Alliance.BLUE, 4);
        assertEquals(1, clear.aimCount());
        assertTrue(clear.startTurn());
    }

    @Test
    public void theWallMarginKeepsTheBumperOffTheWall() {
        // Facing +x at y = 9.5 the footprint is 1.44 in off the wall: fine at 1 in, not at 2 in.
        Pose start = new Pose(110, 9.5, 0);
        List<FloorBall> ahead = balls(ball(120, 9.5));
        assertEquals(1, BallPicker.route(start, ahead, Alliance.BLUE, 4).aimCount());
        BallPicker.WALL_MARGIN_IN = 2;
        assertTrue(BallPicker.route(start, ahead, Alliance.BLUE, 4).isEmpty());
    }

    @Test
    public void redGetsTheBlueCurveRotatedAboutTheFieldCentre() {
        Pose start = new Pose(110, 30, Math.PI / 2 + 0.1);
        List<FloorBall> balls = balls(ball(112, 45), ball(108, 58), ball(113, 72));
        BallCurve blue = BallPicker.route(start, balls, Alliance.BLUE, 3);
        List<FloorBall> mirrored = new ArrayList<>();
        for (FloorBall b : balls) {
            mirrored.add(ball(Field.SIZE_IN - b.x, Field.SIZE_IN - b.y));
        }
        BallCurve red = BallPicker.route(Field.rotate180(start), mirrored, Alliance.RED, 3);
        assertEquals(3, blue.covered().size());
        assertEquals(blue.aimCount(), red.aimCount());
        assertEquals(blue.covered().size(), red.covered().size());
        for (int i = 0; i < blue.covered().size(); i++) {
            assertEquals(Field.SIZE_IN - blue.covered().get(i).x, red.covered().get(i).x, EPS);
            assertEquals(Field.SIZE_IN - blue.covered().get(i).y, red.covered().get(i).y, EPS);
        }
        assertEquals(blue.startTurn(), red.startTurn());
        assertEquals(blue.cost(), red.cost(), 1e-6);
        assertSameRotated(blue.aims(), red.aims());
        assertSameRotated(blue.samples(), red.samples());
        assertSameRotated(Collections.singletonList(blue.end()), Collections.singletonList(red.end()));
    }

    private static void assertSameRotated(List<Pose> blue, List<Pose> red) {
        assertEquals(blue.size(), red.size());
        for (int i = 0; i < blue.size(); i++) {
            Pose expected = Field.rotate180(blue.get(i));
            assertEquals(expected.x(), red.get(i).x(), EPS);
            assertEquals(expected.y(), red.get(i).y(), EPS);
            assertEquals(0, angleDeg(expected.heading(), red.get(i).heading()), 1e-4);
        }
    }

    @Test
    public void unreachableBallsDoNotCrowdOutAReachableOne() {
        Pose start = new Pose(110, 30, 0);
        List<FloorBall> balls = new ArrayList<>();
        // Nine balls along the right wall, all nearer than the reachable one; the robot cannot drive over any.
        for (int i = 0; i < 9; i++) {
            balls.add(ball(140.5, 22 + 4 * i));
        }
        balls.add(ball(115, 100));
        BallCurve route = BallPicker.route(start, balls, Alliance.BLUE, 4);
        assertBallsAt(route, ball(115, 100));
        assertEverySampleFits(route);
    }

    @Test
    public void aRobotOverTheCentreLineGetsNoRoute() {
        Pose start = new Pose(Field.SIZE_IN / 2 - 3, 30, 0);
        assertTrue(BallPicker.route(start, balls(ball(100, 30), ball(110, 40)), Alliance.BLUE, 4).isEmpty());
    }

    @Test
    public void nearTheCentreLineTheCurveStaysOnOurHalf() {
        double mid = Field.SIZE_IN / 2;
        // Facing down the field 1 in from the centre line (below the frame), two balls ahead to either side.
        Pose start = new Pose(mid + 1, 36, -Math.PI / 2);
        List<FloorBall> balls = balls(ball(mid + 3, 24), ball(mid + 12, 20));
        BallCurve route = BallPicker.route(start, balls, Alliance.BLUE, 3);
        assertFalse(route.isEmpty());
        for (Pose p : route.samples()) {
            assertTrue("x " + p.x(), p.x() >= mid);
        }
    }

    @Test
    public void aBallThatPutsTheRobotOnTheHiveRailIsNotPicked() {
        // Ball 3 in past the rail's outer edge: with the centre over it the 9.70 in front bumper is on the rail.
        FieldObstacles.useDefaults();
        Pose start = new Pose(115, 70, Math.PI);
        assertTrue(BallPicker.route(start, balls(ball(Field.BLUE_RAIL_MAX_X + 3, 70)), Alliance.BLUE, 4).isEmpty());
    }

    @Test
    public void aBallUnderTheHiveIsNotReachedInOneCurveFromPoint2() {
        // One curve from the Quality Control Vision watch spot cannot get round the rail's end to a ball under the
        // hive: the pickup detours first (FloorCommandsTest).
        FieldObstacles.useDefaults();
        Pose start = new Pose(114.4942, 21.764, Math.PI);
        assertTrue(BallPicker.route(start, balls(ball(84, 60)), Alliance.BLUE, 4).isEmpty());
    }

    @Test
    public void picksAtMostMaxBallsAndPrefersMoreBalls() {
        Pose start = new Pose(110, 30, Math.toRadians(90));
        // A loose column, 16-18 in apart: a pass can stop after any ball without touching the next.
        List<FloorBall> balls = balls(ball(111, 46), ball(108, 63), ball(112, 81), ball(109, 98), ball(112, 115));
        assertEquals(4, BallPicker.route(start, balls, Alliance.BLUE, 4).covered().size());
        assertEquals(2, BallPicker.route(start, balls, Alliance.BLUE, 2).covered().size());
        BallPicker.MAX_BALLS = 3;
        assertEquals(3, BallPicker.route(start, balls, Alliance.BLUE, 4).covered().size());
    }

    @Test
    public void noBallsNoRoute() {
        assertTrue(BallPicker.route(new Pose(110, 30, 0), Collections.<FloorBall>emptyList(), Alliance.BLUE, 4)
                .isEmpty());
        assertTrue(BallPicker.route(new Pose(110, 30, 0), balls(ball(125, 25)), Alliance.BLUE, 0).isEmpty());
    }

    @Test
    public void aHairpinOrderIsRejectedForItsCurvature() {
        // Up to A, then back down-right to B 7 in away: the curve doubles back through a radius far under 8 in.
        // Everything else about it is safe (it is fine with no radius limit), so the curvature alone rejects it.
        Pose start = new Pose(105, 30, Math.toRadians(90));
        FloorBall a = ball(105, 50);
        FloorBall b = ball(110, 45);
        BallPicker.MIN_RADIUS_IN = 0;
        assertTrue(BallPicker.cost(start, balls(a, b), Alliance.BLUE) < Double.POSITIVE_INFINITY);
        BallPicker.MIN_RADIUS_IN = 8;
        assertTrue(maxCurvature(BallPicker.curve(start, balls(a, b))) > 1.0 / 8);
        assertEquals(Double.POSITIVE_INFINITY, BallPicker.cost(start, balls(a, b), Alliance.BLUE), 0);
        BallCurve chosen = BallPicker.route(start, balls(a, b), Alliance.BLUE, 2);
        assertFalse(chosen.isEmpty());
        assertEverySampleFits(chosen);
        // The planner checks the radius at its safety samples (<= 1 in apart); between them the peak can be a hair
        // higher, so allow 5 %.
        assertTrue("chosen curve too tight", maxCurvature(chosen) <= 1.05 / 8);
        assertFalse("the hairpin order was chosen", chosen.aimCount() == 2
                && Math.abs(chosen.aims().get(0).y() - 50) < EPS);
    }

    @Test
    public void everyPlannedCurveRespectsTheMinimumRadius() {
        Pose start = new Pose(110, 30, Math.toRadians(90));
        List<FloorBall> balls = balls(ball(110, 50), ball(120, 52), ball(125, 40), ball(115, 65), ball(105, 75));
        BallCurve route = BallPicker.route(start, balls, Alliance.BLUE, 4);
        assertFalse(route.isEmpty());
        assertTrue("max curvature " + maxCurvature(route), maxCurvature(route) <= 1.05 / BallPicker.MIN_RADIUS_IN);
    }

    private static double maxCurvature(BallCurve curve) {
        double worst = 0;
        for (int seg = 0; seg < curve.segmentCount(); seg++) {
            for (int s = 0; s <= 400; s++) {
                worst = Math.max(worst, curve.curvature(seg, s / 400.0));
            }
        }
        return worst;
    }

    @Test
    public void theAllocationFreeFootprintCheckAgreesWithField() {
        FieldObstacles.useDefaults();
        int checked = 0;
        for (double x = -2; x <= Field.SIZE_IN + 2; x += 1.25) {
            for (double y = -2; y <= Field.SIZE_IN + 2; y += 1.25) {
                for (int deg = 0; deg < 360; deg += 15) {
                    double h = Math.toRadians(deg);
                    boolean field = Field.insideWalls(x, y, h, BallPicker.WALL_MARGIN_IN)
                            && Field.clearOfObstacles(x, y, h);
                    assertEquals(String.format(Locale.US, "(%.2f, %.2f, %d deg)", x, y, deg), field,
                            BallPicker.footprintFits(x, y, h));
                    checked++;
                }
            }
        }
        assertTrue(checked > 300000);
    }

    // ---- intake coverage ----

    @Test
    public void coverageIsTheWholeBallInsideTheOpeningAsTheFrontPasses() {
        // Robot at the origin facing +x: forward = x, left = y. Opening half-width for the whole ball: 4.975 in.
        assertEquals(BallPicker.COVERED, BallPicker.coverage(0, 0, 1, 0, 9.0, 4.9));
        assertEquals(BallPicker.COVERED, BallPicker.coverage(0, 0, 1, 0, 0.5, -4.9));
        assertEquals(BallPicker.HIT, BallPicker.coverage(0, 0, 1, 0, 5, 5.1));
        assertEquals(BallPicker.HIT, BallPicker.coverage(0, 0, 1, 0, 5, -8.0));
        assertEquals(BallPicker.HIT, BallPicker.coverage(0, 0, 1, 0, -3, 0));
        assertEquals(BallPicker.CLEAR, BallPicker.coverage(0, 0, 1, 0, 10.5, 0));
        assertEquals(BallPicker.CLEAR, BallPicker.coverage(0, 0, 1, 0, 5, 8.5));
        assertEquals(BallPicker.CLEAR, BallPicker.coverage(0, 0, 1, 0, -7.5, 0));
        // Facing +y: the same ball 9 in ahead, 4.9 in to the right.
        assertEquals(BallPicker.COVERED, BallPicker.coverage(0, 0, 0, 1, 4.9, 9.0));
        BallPicker.EDGE_GRAB_IN = 0.5;
        assertEquals(BallPicker.COVERED, BallPicker.coverage(0, 0, 1, 0, 5, 5.1));
    }

    @Test
    public void aColumnStraightAheadIsOneStraightPass() {
        // Four balls 8-12 in apart ahead of the robot, within +-3 in of its heading line.
        Pose start = new Pose(105, 20, Math.PI / 2);
        List<FloorBall> balls = balls(ball(107, 36), ball(102, 46), ball(108, 56), ball(103, 67));
        BallCurve route = BallPicker.route(start, balls, Alliance.BLUE, 4);
        assertEquals(4, route.covered().size());
        assertNoBumps(route, balls);
        double turned = turning(route);
        System.out.printf(Locale.US, "BallPicker: column plan %d aim(s), %.1f deg of turning, worst coverage margin"
                + " %.2f in%n", route.aimCount(), turned, worstMargin(route, balls));
        assertTrue("aims " + route.aimCount() + ", turning " + turned + " deg",
                route.aimCount() == 1 || turned < 10);
    }

    @Test
    public void aColumnAtTheFullSpreadIsOneStraightPassAlongTheHeading() {
        // The requirement's envelope: laterals up to +-4.7 in of the heading line, 8-12 in apart forward. Only a pass
        // within a hair of the heading line takes all four.
        Pose start = new Pose(105, 20, Math.PI / 2);
        List<FloorBall> balls = balls(ball(109.7, 36), ball(100.3, 46), ball(109.5, 56), ball(100.5, 67));
        BallCurve route = BallPicker.route(start, balls, Alliance.BLUE, 4);
        assertEquals(4, route.covered().size());
        assertNoBumps(route, balls);
        double turned = turning(route);
        System.out.printf(Locale.US, "BallPicker: full-spread column plan %d aim(s), %.1f deg of turning, worst"
                + " coverage margin %.2f in%n", route.aimCount(), turned, worstMargin(route, balls));
        assertTrue("aims " + route.aimCount() + ", turning " + turned + " deg",
                route.aimCount() == 1 || turned < 10);
    }

    @Test
    public void everyAimHasABall() {
        Pose start = new Pose(105, 20, Math.PI / 2);
        List<FloorBall> balls = balls(ball(109.7, 36), ball(100.3, 46), ball(109.5, 56), ball(100.5, 67),
                ball(120, 50), ball(127, 52));
        for (FloorBall aim : BallPicker.aims(start, balls)) {
            boolean near = false;
            for (FloorBall b : balls) {
                near |= Math.hypot(b.x - aim.x, b.y - aim.y) <= BallPicker.openingHalfWidth() + 1e-6;
            }
            assertTrue("aim (" + aim.x + ", " + aim.y + ") has no ball", near);
        }
    }

    // ---- stages: four balls first ----

    /** Two pairs far apart sideways: one curve takes only one pair (2 balls). */
    private static final Pose PAIRS_START = new Pose(115, 20, Math.PI / 2);

    private static List<FloorBall> pairs() {
        return balls(ball(105, 50), ball(105, 58), ball(128, 40), ball(128, 48));
    }

    /** Walk every stage's samples in order: no ball enters the footprint before it is taken; covered() complete. */
    private static void assertPlanNoBumps(BallPlan plan, List<FloorBall> balls) {
        boolean[] taken = new boolean[balls.size()];
        for (BallCurve stage : plan.stages()) {
            assertEverySampleFits(stage);
            // Fix 7: a turn in place runs the intake, so the grab zone sweeping round takes balls too.
            if (stage.startTurn()) {
                Pose s = stage.start();
                double from = stage.robotHeading();
                double sweep = Math.atan2(Math.sin(s.heading() - from), Math.cos(s.heading() - from));
                for (int k = 0; k <= 36; k++) {
                    double h = from + sweep * k / 36;
                    for (int i = 0; i < balls.size(); i++) {
                        if (!taken[i] && (BallPicker.inGrabZone(s.x(), s.y(), Math.cos(h), Math.sin(h),
                                balls.get(i).x, balls.get(i).y) || BallPicker.coverage(s.x(), s.y(), Math.cos(h),
                                Math.sin(h), balls.get(i).x, balls.get(i).y) == BallPicker.COVERED)) {
                            taken[i] = true;
                        }
                    }
                }
            }
            for (Pose p : stage.samples()) {
                double tx = Math.cos(p.heading());
                double ty = Math.sin(p.heading());
                for (int i = 0; i < balls.size(); i++) {
                    if (taken[i]) {
                        continue;
                    }
                    int c = BallPicker.coverage(p.x(), p.y(), tx, ty, balls.get(i).x, balls.get(i).y);
                    assertTrue(String.format(Locale.US, "ball (%.1f, %.1f) bumped at (%.1f, %.1f)", balls.get(i).x,
                            balls.get(i).y, p.x(), p.y()), c != BallPicker.HIT);
                    taken[i] = c == BallPicker.COVERED;
                }
            }
            // Fix 7: the robot stops at the stage end with the intake on: its grab zone is taken too.
            Pose e = stage.end();
            for (int i = 0; i < balls.size(); i++) {
                if (!taken[i] && BallPicker.inGrabZone(e.x(), e.y(), Math.cos(e.heading()), Math.sin(e.heading()),
                        balls.get(i).x, balls.get(i).y)) {
                    taken[i] = true;
                }
            }
        }
        int n = 0;
        for (boolean b : taken) {
            n += b ? 1 : 0;
        }
        assertEquals("covered() vs the samples", n, plan.covered().size());
    }

    @Test
    public void twoPairsFarApartSidewaysAreAllTakenInTwoStages() {
        assertEquals(2, BallPicker.route(PAIRS_START, pairs(), Alliance.BLUE, 4).covered().size());
        BallPlan plan = BallPicker.plan(PAIRS_START, pairs(), Alliance.BLUE, 4);
        System.out.printf(Locale.US, "BallPicker: pairs plan %d stage(s), takes %d, cost %.1f%n", plan.stageCount(),
                plan.covered().size(), plan.cost());
        assertEquals(4, plan.covered().size());
        assertEquals(2, plan.stageCount());
        assertPlanNoBumps(plan, pairs());
    }

    @Test
    public void aBallBesideTheStartOfAColumnGetsASecondStage() {
        Pose start = new Pose(110, 30, Math.PI / 2);
        List<FloorBall> balls = balls(ball(110, 46), ball(110, 56), ball(110, 66), ball(122, 40));
        assertEquals(3, BallPicker.route(start, balls, Alliance.BLUE, 4).covered().size());
        BallPlan plan = BallPicker.plan(start, balls, Alliance.BLUE, 4);
        assertEquals(4, plan.covered().size());
        assertEquals(2, plan.stageCount());
        assertPlanNoBumps(plan, balls);
    }

    @Test
    public void aColumnOfFourIsStillOneStage() {
        Pose start = new Pose(105, 20, Math.PI / 2);
        List<FloorBall> balls = balls(ball(107, 36), ball(102, 46), ball(108, 56), ball(103, 67));
        BallPlan plan = BallPicker.plan(start, balls, Alliance.BLUE, 4);
        assertEquals(4, plan.covered().size());
        assertEquals(1, plan.stageCount());
    }

    @Test
    public void theHopperLimitHoldsAcrossStages() {
        for (int max = 1; max <= 4; max++) {
            BallPlan plan = BallPicker.plan(PAIRS_START, pairs(), Alliance.BLUE, max);
            assertEquals("max " + max, max, plan.covered().size());
            assertPlanNoBumps(plan, pairs());
        }
    }

    @Test
    public void eachStageStartsWhereTheLastEndedFacingTheSameWay() {
        BallPlan plan = BallPicker.plan(PAIRS_START, pairs(), Alliance.BLUE, 4);
        assertEquals(2, plan.stageCount());
        Pose end = plan.stages().get(0).end();
        BallCurve second = plan.stages().get(1);
        assertEquals(end.x(), second.start().x(), 1e-9);
        assertEquals(end.y(), second.start().y(), 1e-9);
        assertEquals(0, angleDeg(end.heading(), second.robotHeading()), 1e-6);
    }

    @Test
    public void redGetsTheBlueStagesRotated() {
        BallPlan blue = BallPicker.plan(PAIRS_START, pairs(), Alliance.BLUE, 4);
        List<FloorBall> mirrored = new ArrayList<>();
        for (FloorBall b : pairs()) {
            mirrored.add(ball(Field.SIZE_IN - b.x, Field.SIZE_IN - b.y));
        }
        BallPlan red = BallPicker.plan(Field.rotate180(PAIRS_START), mirrored, Alliance.RED, 4);
        assertEquals(blue.stageCount(), red.stageCount());
        assertEquals(blue.cost(), red.cost(), 1e-6);
        for (int s = 0; s < blue.stageCount(); s++) {
            assertSameRotated(blue.stages().get(s).samples(), red.stages().get(s).samples());
        }
    }

    @Test
    public void planningStagesIsFast() {
        // The pairs plus four balls scattered over the open floor (found by search): no single curve takes 4, so the
        // stage search runs over 8 balls (STAGE1_CANDIDATES first stages, each followed by up to MAX_STAGES - 1 more).
        List<FloorBall> balls = new ArrayList<>(pairs());
        balls.addAll(balls(ball(117, 54), ball(132, 109), ball(99, 116), ball(132, 75)));
        long worst = 0;
        long first = 0;
        BallPlan plan = null;
        for (int i = 0; i < 30; i++) {
            long t0 = System.nanoTime();
            plan = BallPicker.plan(PAIRS_START, balls, Alliance.BLUE, 4);
            plan.samples();
            long dt = System.nanoTime() - t0;
            if (i == 0) {
                first = dt;
            }
            if (i >= 10) {
                worst = Math.max(worst, dt);
            }
        }
        System.out.printf(Locale.US, "BallPicker: plan() with stages, 8 balls: first %.2f ms, warm worst %.2f ms,"
                + " %d stage(s) taking %d%n", first / 1e6, worst / 1e6, plan.stageCount(), plan.covered().size());
        assertEquals(4, plan.covered().size());
        assertTrue(BallPicker.route(PAIRS_START, balls, Alliance.BLUE, 4).covered().size() < 4);
        assertTrue("worst " + worst / 1e6 + " ms", worst < 200e6);
    }

    // ---- where the run ends ----

    /** Forward offset of a ball from the curve's end pose (FRONT - END_PAST = the front bumper END_PAST past it). */
    private static double forwardAtEnd(BallCurve curve, FloorBall b) {
        Pose e = curve.end();
        return (b.x - e.x()) * Math.cos(e.heading()) + (b.y - e.y()) * Math.sin(e.heading());
    }

    @Test
    public void aSingleBallAheadEndsWithTheFrontBumperEndPastBeyondIt() {
        Pose start = new Pose(110, 30, Math.PI / 2);
        FloorBall b = ball(110, 60);
        BallCurve route = BallPicker.route(start, balls(b), Alliance.BLUE, 4);
        assertEquals(1, route.covered().size());
        double forward = forwardAtEnd(route, b);
        System.out.printf(Locale.US, "BallPicker: single ball, front bumper %.2f in past it at the end%n",
                Field.ROBOT_FRONT_IN - forward);
        assertEquals(Field.ROBOT_FRONT_IN - BallPicker.END_PAST_IN, forward, 0.5);
        assertEquals(60 - Field.ROBOT_FRONT_IN + BallPicker.END_PAST_IN, route.end().y(), 0.5);
    }

    @Test
    public void aColumnEndsEndPastBeyondTheFarthestBallNotFifteenInches() {
        Pose start = new Pose(105, 20, Math.PI / 2);
        List<FloorBall> balls = balls(ball(107, 36), ball(102, 46), ball(108, 56), ball(103, 67));
        BallCurve route = BallPicker.route(start, balls, Alliance.BLUE, 4);
        assertEquals(4, route.covered().size());
        // The farthest ball is the one furthest forward of the end pose: the front bumper is END_PAST_IN past it.
        double farthest = -Double.MAX_VALUE;
        for (FloorBall b : balls) {
            farthest = Math.max(farthest, forwardAtEnd(route, b));
        }
        assertEquals(Field.ROBOT_FRONT_IN - BallPicker.END_PAST_IN, farthest, 0.5);
    }

    @Test
    public void aBallFortyDegreesOffTheHeadingIsTakenByTurningFirst() {
        // 40 deg right of the heading, 20 in away, open floor: no curve leaving along the heading can bend that hard
        // within MIN_RADIUS_IN, and START_TURN_DEG (45) does not force a turn, so turning first must be tried.
        Pose start = new Pose(100, 30, Math.PI / 2);
        FloorBall b = ball(100 + 20 * Math.cos(Math.toRadians(50)), 30 + 20 * Math.sin(Math.toRadians(50)));
        BallCurve route = BallPicker.route(start, balls(b), Alliance.BLUE, 4);
        assertEquals(1, route.covered().size());
        assertTrue(route.startTurn());
        assertEverySampleFits(route);
    }

    @Test
    public void twoBallsThirtyFiveToFiftyDegreesOffTheHeadingAreBothTaken() {
        Pose start = new Pose(100, 30, Math.PI / 2);
        List<FloorBall> balls = balls(
                ball(100 + 25 * Math.cos(Math.toRadians(50)), 30 + 25 * Math.sin(Math.toRadians(50))),
                ball(100 + 38 * Math.cos(Math.toRadians(45)), 30 + 38 * Math.sin(Math.toRadians(45))));
        BallCurve route = BallPicker.route(start, balls, Alliance.BLUE, 4);
        assertEquals(2, route.covered().size());
        assertEverySampleFits(route);
        assertNoBumps(route, balls);
    }

    // ---- why a seen ball is not in the plan ----

    @Test
    public void eachSeenBallThatIsNotTakenGetsAReason() {
        Pose start = new Pose(110, 20, Math.PI / 2);
        FloorBall taken = ball(110, 50);
        FloorBall otherHalf = ball(40, 50);
        FloorBall corner = ball(140.5, 60);
        // Off to the right of the pass to `taken`, so a pass at it alone does not sweep `taken` as well.
        FloorBall far = ball(130, 75);
        List<FloorBall> seen = balls(taken, otherHalf, corner, far);
        BallCurve plan = BallPicker.route(start, seen, Alliance.BLUE, 1);
        List<String> why = BallPicker.whyNot(start, seen, Alliance.BLUE, 1, plan);
        assertEquals(4, why.size());
        assertEquals("", why.get(0));
        assertEquals(BallPicker.WHY_OTHER_HALF, why.get(1));
        assertEquals(BallPicker.WHY_UNREACHABLE, why.get(2));
        assertEquals(BallPicker.WHY_NOT_BEST, why.get(3));
    }

    @Test
    public void aBallThatOnlyComesWithAnotherIsOverMax() {
        // Two balls 8 in apart straight ahead: any pass taking the first sweeps the second, so with room for one
        // neither can be taken.
        Pose start = new Pose(110, 20, Math.PI / 2);
        List<FloorBall> seen = balls(ball(110, 40), ball(110, 46));
        BallCurve plan = BallPicker.route(start, seen, Alliance.BLUE, 1);
        List<String> why = BallPicker.whyNot(start, seen, Alliance.BLUE, 1, plan);
        assertEquals(BallPicker.WHY_OVER_MAX, why.get(1));
    }

    @Test
    public void aBallEveryPassWouldBumpSaysBumped() {
        // T straight ahead, G 6 in to its right and nearer: any pass at G alone pushes T or the other way round, and
        // with room for one ball neither can be taken.
        Pose start = new Pose(110, 20, Math.PI / 2);
        List<FloorBall> seen = balls(ball(110, 60), ball(116, 52));
        BallCurve plan = BallPicker.route(start, seen, Alliance.BLUE, 1);
        List<String> why = BallPicker.whyNot(start, seen, Alliance.BLUE, 1, plan);
        assertTrue(why.toString(), why.contains(BallPicker.WHY_BUMPED));
    }

    @Test
    public void twoBallsFarApartSidewaysNeedTwoAims() {
        Pose start = new Pose(110, 20, Math.PI / 2);
        List<FloorBall> balls = balls(ball(104, 45), ball(124, 75));
        BallCurve route = BallPicker.route(start, balls, Alliance.BLUE, 4);
        assertEquals(2, route.covered().size());
        assertEquals(2, route.aimCount());
        assertNoBumps(route, balls);
    }

    @Test
    public void aPairMidpointAimTakesTwoSideBySideBalls() {
        // 8 in apart across the path: aiming at either centre puts the other under a side bumper.
        Pose start = new Pose(110, 20, Math.PI / 2);
        List<FloorBall> balls = balls(ball(113, 50), ball(121, 50));
        assertEquals(Double.POSITIVE_INFINITY,
                BallPicker.check(start, balls(ball(113, 50)), balls, Alliance.BLUE, 4).cost(), 0);
        BallCurve route = BallPicker.route(start, balls, Alliance.BLUE, 4);
        assertEquals(2, route.covered().size());
        assertEquals(1, route.aimCount());
        assertEquals(117, route.aims().get(0).x(), EPS);
        assertEquals(50, route.aims().get(0).y(), EPS);
        assertNoBumps(route, balls);
    }

    @Test
    public void aChainThatGrazesABallWithASideBumperIsRejected() {
        // Straight at T, G sits 6 in off the line: past the opening (4.975), inside the side bumper (8.06).
        Pose start = new Pose(110, 20, Math.PI / 2);
        FloorBall t = ball(110, 60);
        FloorBall g = ball(116, 40);
        BallCurve alone = BallPicker.check(start, balls(t), balls(t), Alliance.BLUE, 4);
        assertTrue(alone.cost() < Double.POSITIVE_INFINITY);
        assertEquals(Double.POSITIVE_INFINITY, BallPicker.check(start, balls(t), balls(t, g), Alliance.BLUE, 4).cost(),
                0);
        BallCurve route = BallPicker.route(start, balls(t, g), Alliance.BLUE, 4);
        assertFalse(route.isEmpty());
        assertNoBumps(route, balls(t, g));
    }

    @Test
    public void coverageRespectsMaxBalls() {
        // A tight column, 10 in apart: with room for 2 the plan must take exactly 2 and stop before touching the
        // third (the run ends END_PAST_IN after the second).
        Pose start = new Pose(105, 20, Math.PI / 2);
        List<FloorBall> balls = balls(ball(106, 36), ball(104, 46), ball(106, 56), ball(104, 66));
        BallCurve two = BallPicker.route(start, balls, Alliance.BLUE, 2);
        assertEquals(2, two.covered().size());
        assertNoBumps(two, balls);
        assertEquals(sweptCount(two, balls), two.covered().size());
        BallCurve four = BallPicker.route(start, balls, Alliance.BLUE, 4);
        assertEquals(4, four.covered().size());
    }

    /** Walk the planned samples: no ball enters the footprint before it is in the intake; covered() is complete. */
    private static void assertNoBumps(BallCurve curve, List<FloorBall> balls) {
        boolean[] taken = new boolean[balls.size()];
        for (Pose p : curve.samples()) {
            double tx = Math.cos(p.heading());
            double ty = Math.sin(p.heading());
            for (int i = 0; i < balls.size(); i++) {
                if (taken[i]) {
                    continue;
                }
                int c = BallPicker.coverage(p.x(), p.y(), tx, ty, balls.get(i).x, balls.get(i).y);
                assertTrue(String.format(Locale.US, "ball (%.1f, %.1f) bumped at (%.1f, %.1f)", balls.get(i).x,
                        balls.get(i).y, p.x(), p.y()), c != BallPicker.HIT);
                taken[i] = c == BallPicker.COVERED;
            }
        }
        int n = 0;
        for (boolean b : taken) {
            n += b ? 1 : 0;
        }
        assertEquals("covered() vs the samples", n, curve.covered().size());
    }

    private static int sweptCount(BallCurve curve, List<FloorBall> balls) {
        int n = 0;
        for (FloorBall b : balls) {
            for (Pose p : curve.samples()) {
                if (BallPicker.coverage(p.x(), p.y(), Math.cos(p.heading()), Math.sin(p.heading()), b.x, b.y)
                        == BallPicker.COVERED) {
                    n++;
                    break;
                }
            }
        }
        return n;
    }

    /** Total |heading change| along the samples, degrees. */
    private static double turning(BallCurve curve) {
        double sum = 0;
        List<Pose> s = curve.samples();
        for (int i = 1; i < s.size(); i++) {
            sum += angleDeg(s.get(i).heading(), s.get(i - 1).heading());
        }
        return sum;
    }

    /** Smallest (opening half-width - |lateral|) of any covered ball at the sample where it is most centred. */
    private static double worstMargin(BallCurve curve, List<FloorBall> balls) {
        double half = BallPicker.INTAKE_WIDTH_IN / 2 - BallGeometry.BALL_RADIUS_IN + BallPicker.EDGE_GRAB_IN;
        double worst = Double.MAX_VALUE;
        for (FloorBall b : balls) {
            double best = -Double.MAX_VALUE;
            for (Pose p : curve.samples()) {
                double tx = Math.cos(p.heading());
                double ty = Math.sin(p.heading());
                double f = (b.x - p.x()) * tx + (b.y - p.y()) * ty;
                double l = -(b.x - p.x()) * ty + (b.y - p.y()) * tx;
                if (f >= 0 && f <= Field.ROBOT_FRONT_IN) {
                    best = Math.max(best, half - Math.abs(l));
                }
            }
            worst = Math.min(worst, best);
        }
        return worst;
    }

    @Test
    public void planningEightCandidatesForFourBallsIsFast() {
        // Open blue floor: all 8 balls survive the pre-filter and many 4-ball orders are safe. Timed twice: as planned
        // (the bound prunes), and with the bound off - every order of 4 is walked, the worst this geometry can cost.
        // The unpruned answer must be the same.
        Pose start = new Pose(110, 25, Math.toRadians(90));
        List<FloorBall> open = balls(ball(105, 40), ball(115, 40), ball(105, 55), ball(115, 55), ball(110, 70),
                ball(120, 70), ball(104, 85), ball(122, 50));
        assertEquals(8, BallPicker.candidates(start, open).size());
        long first = 0;
        long worstPruned = 0;
        long worstUnpruned = 0;
        BallCurve pruned = null;
        BallCurve unpruned = null;
        for (int i = 0; i < 40; i++) {
            BallPicker.boundPruning = true;
            long t0 = System.nanoTime();
            // samples() too: FloorCommands.plan builds them for telemetry.
            pruned = BallPicker.route(start, open, Alliance.BLUE, 4);
            pruned.samples();
            long t1 = System.nanoTime();
            BallPicker.boundPruning = false;
            unpruned = BallPicker.route(start, open, Alliance.BLUE, 4);
            unpruned.samples();
            long t2 = System.nanoTime();
            if (i == 0) {
                first = t1 - t0;
            }
            if (i >= 10) {
                worstPruned = Math.max(worstPruned, t1 - t0);
                worstUnpruned = Math.max(worstUnpruned, t2 - t1);
            }
        }
        BallPicker.boundPruning = true;
        assertEquals(4, pruned.covered().size());
        assertEquals(pruned.cost(), unpruned.cost(), 1e-9);
        assertEquals(pruned.aimCount(), unpruned.aimCount());
        for (int i = 0; i < pruned.aimCount(); i++) {
            assertEquals(pruned.aims().get(i).x(), unpruned.aims().get(i).x(), EPS);
            assertEquals(pruned.aims().get(i).y(), unpruned.aims().get(i).y(), EPS);
        }
        System.out.printf(Locale.US, "BallPicker: route() + samples(), 8 candidates x 4 balls: first call %.2f ms;"
                + " warm worst %.2f ms pruned, %.2f ms with the bound off%n", first / 1e6, worstPruned / 1e6,
                worstUnpruned / 1e6);
        assertTrue("worst " + worstUnpruned / 1e6 + " ms", worstUnpruned < 100e6);
    }

    @Test
    public void planningAFullAimListIsFast() {
        // Ten balls spread up the open blue floor: 8 centre aims plus heading-line aims fill MAX_AIMS. Timed with
        // the bound off (every sequence of up to 4 aims walked), and the answer must match the pruned one.
        Pose start = new Pose(110, 22, Math.PI / 2);
        List<FloorBall> balls = balls(ball(104, 40), ball(112, 42), ball(120, 48), ball(106, 58), ball(114, 60),
                ball(108, 76), ball(118, 80), ball(104, 92), ball(112, 96), ball(122, 104));
        assertEquals(BallPicker.MAX_AIMS, BallPicker.aims(start, balls).size());
        long worstPruned = 0;
        long worstUnpruned = 0;
        BallCurve pruned = null;
        BallCurve unpruned = null;
        for (int i = 0; i < 30; i++) {
            BallPicker.boundPruning = true;
            long t0 = System.nanoTime();
            pruned = BallPicker.route(start, balls, Alliance.BLUE, 4);
            pruned.samples();
            long t1 = System.nanoTime();
            BallPicker.boundPruning = false;
            unpruned = BallPicker.route(start, balls, Alliance.BLUE, 4);
            unpruned.samples();
            long t2 = System.nanoTime();
            if (i >= 10) {
                worstPruned = Math.max(worstPruned, t1 - t0);
                worstUnpruned = Math.max(worstUnpruned, t2 - t1);
            }
        }
        BallPicker.boundPruning = true;
        // The cap fills with centres and heading-line aims here (no midpoint is offered); turning first finds 4.
        assertEquals(4, pruned.covered().size());
        assertEquals(unpruned.covered().size(), pruned.covered().size());
        assertEquals(pruned.cost(), unpruned.cost(), 1e-9);
        assertNoBumps(pruned, balls);
        System.out.printf(Locale.US, "BallPicker: route() + samples(), %d aims x 4 balls: warm worst"
                + " %.2f ms pruned, %.2f ms with the bound off; plan %d aim(s)%n", BallPicker.MAX_AIMS,
                worstPruned / 1e6, worstUnpruned / 1e6, pruned.aimCount());
        // Alone this is ~4 ms; in the full parallel suite GC and other test JVMs push single runs to ~50 ms, so the
        // bound only catches real regressions.
        assertTrue("worst " + worstUnpruned / 1e6 + " ms", worstUnpruned < 100e6);
    }
}
