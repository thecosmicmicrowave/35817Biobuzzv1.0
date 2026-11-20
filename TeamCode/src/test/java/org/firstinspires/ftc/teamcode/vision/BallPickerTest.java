package org.firstinspires.ftc.teamcode.vision;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Field;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

public class BallPickerTest {

    private static final double EPS = 1e-6;
    private double[] saved;
    private int savedMax;
    private double[] savedFrame;

    @Before
    public void setUp() {
        saved = new double[] {BallPicker.MERGE_IN, BallPicker.HALF_MARGIN_IN, BallPicker.INTAKE_REACH_IN,
                BallPicker.OVERSHOOT_IN};
        savedMax = BallPicker.MAX_BALLS;
        BallPicker.MERGE_IN = 3;
        BallPicker.HALF_MARGIN_IN = 2;
        BallPicker.INTAKE_REACH_IN = 8.3;
        BallPicker.OVERSHOOT_IN = 3;
        BallPicker.MAX_BALLS = 4;
        savedFrame = new double[] {Field.FRAME_MIN_X, Field.FRAME_MAX_X, Field.FRAME_MIN_Y, Field.FRAME_MAX_Y};
        Field.FRAME_MIN_X = 52.5 - (144 - Field.SIZE_IN) / 2;
        Field.FRAME_MAX_X = 91.5 - (144 - Field.SIZE_IN) / 2;
        Field.FRAME_MIN_Y = 47.3 - (144 - Field.SIZE_IN) / 2;
        Field.FRAME_MAX_Y = 96.7 - (144 - Field.SIZE_IN) / 2;
    }

    @After
    public void tearDown() {
        BallPicker.MERGE_IN = saved[0];
        BallPicker.HALF_MARGIN_IN = saved[1];
        BallPicker.INTAKE_REACH_IN = saved[2];
        BallPicker.OVERSHOOT_IN = saved[3];
        BallPicker.MAX_BALLS = savedMax;
        Field.FRAME_MIN_X = savedFrame[0];
        Field.FRAME_MAX_X = savedFrame[1];
        Field.FRAME_MIN_Y = savedFrame[2];
        Field.FRAME_MAX_Y = savedFrame[3];
    }

    private static FloorBall ball(double x, double y) {
        return new FloorBall(x, y);
    }

    private static double pathLength(Pose start, List<Pose> route) {
        double total = 0;
        double x = start.x();
        double y = start.y();
        for (Pose p : route) {
            total += Math.hypot(p.x() - x, p.y() - y);
            x = p.x();
            y = p.y();
        }
        return total;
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

    @Test
    public void oneBallTargetStopsShortSoTheBallEndsInTheIntake() {
        Pose start = new Pose(110, 30, 0);
        List<Pose> route = BallPicker.route(start, Collections.singletonList(ball(130, 30)), Alliance.BLUE, 4);
        assertEquals(1, route.size());
        assertEquals(130 - (8.3 - 3), route.get(0).x(), EPS);
        assertEquals(30, route.get(0).y(), EPS);
        assertEquals(0, route.get(0).heading(), EPS);
    }

    @Test
    public void ballsOnTheOtherHalfAreNeverPicked() {
        Pose start = new Pose(110, 30, 0);
        List<Pose> route = BallPicker.route(start, Arrays.asList(ball(40, 30), ball(120, 25)), Alliance.BLUE, 4);
        assertEquals(1, route.size());
        for (Pose p : route) {
            assertTrue(p.x() >= Field.SIZE_IN / 2);
        }
    }

    @Test
    public void aBallAgainstTheWallThatTheRobotCannotReachIsDropped() {
        Pose start = new Pose(110, 30, 0);
        // A ball tight in the corner: the intake would have to go through the wall to reach it.
        List<Pose> route = BallPicker.route(start, Collections.singletonList(ball(140.5, 1)), Alliance.BLUE, 4);
        assertTrue(route.isEmpty());
    }

    @Test
    public void aBallNearTheWallThatIsReachableIsPicked() {
        Pose start = new Pose(110, 30, 0);
        List<Pose> route = BallPicker.route(start, Collections.singletonList(ball(130, 12)), Alliance.BLUE, 4);
        assertEquals(1, route.size());
        Pose p = route.get(0);
        assertTrue(Field.insideWalls(p.x(), p.y(), p.heading(), 0));
    }

    @Test
    public void aTurnInPlaceThatSweepsThroughAWallIsRejected() {
        // Ball straight behind: the 180 deg turn at the start passes 45 deg, where the footprint reaches 10.5 in
        // below the centre. At y = 10 that is through the wall, though both ends of the turn fit.
        List<FloorBall> behind = Collections.singletonList(ball(90, 10));
        assertTrue(BallPicker.route(new Pose(110, 10, 0), behind, Alliance.BLUE, 4).isEmpty());
        // The same turn 4 in further from the wall clears.
        assertEquals(1, BallPicker.route(new Pose(110, 14, 0), Collections.singletonList(ball(90, 14)),
                Alliance.BLUE, 4).size());
    }

    @Test
    public void theWallMarginKeepsTheBumperOffTheWall() {
        // Facing +x at y = 9.5 the footprint is 1.44 in off the wall: fine at 1 in, not at 2 in.
        Pose start = new Pose(110, 9.5, 0);
        List<FloorBall> ahead = Collections.singletonList(ball(130, 9.5));
        assertEquals(1, BallPicker.route(start, ahead, Alliance.BLUE, 4).size());
        double saved = BallPicker.WALL_MARGIN_IN;
        try {
            BallPicker.WALL_MARGIN_IN = 2;
            assertTrue(BallPicker.route(start, ahead, Alliance.BLUE, 4).isEmpty());
        } finally {
            BallPicker.WALL_MARGIN_IN = saved;
        }
    }

    @Test
    public void redGetsTheBlueRouteRotatedAboutTheFieldCentre() {
        Pose start = new Pose(100, 30, 0.3);
        // Left to right is clearly the shortest order, so there is no tie to break differently on red.
        List<FloorBall> balls = Arrays.asList(ball(125, 22), ball(112, 32), ball(120, 45));
        List<Pose> blue = BallPicker.route(start, balls, Alliance.BLUE, 3);
        List<FloorBall> mirrored = new ArrayList<>();
        for (FloorBall b : balls) {
            mirrored.add(ball(Field.SIZE_IN - b.x, Field.SIZE_IN - b.y));
        }
        List<Pose> red = BallPicker.route(Field.rotate180(start), mirrored, Alliance.RED, 3);
        assertEquals(3, blue.size());
        assertEquals(blue.size(), red.size());
        for (int i = 0; i < blue.size(); i++) {
            Pose expected = Field.rotate180(blue.get(i));
            assertEquals(expected.x(), red.get(i).x(), EPS);
            assertEquals(expected.y(), red.get(i).y(), EPS);
            assertEquals(Math.sin(expected.heading()), Math.sin(red.get(i).heading()), EPS);
            assertEquals(Math.cos(expected.heading()), Math.cos(red.get(i).heading()), EPS);
        }
    }

    @Test
    public void unreachableBallsDoNotCrowdOutAReachableOne() {
        Pose start = new Pose(110, 30, 0);
        List<FloorBall> balls = new ArrayList<>();
        // Nine balls along the right wall, all nearer than the reachable one; the intake would go through the wall.
        for (int i = 0; i < 9; i++) {
            balls.add(ball(140.5, 22 + 4 * i));
        }
        balls.add(ball(115, 100));
        List<Pose> route = BallPicker.route(start, balls, Alliance.BLUE, 4);
        assertEquals(1, route.size());
        assertEquals(115, route.get(0).x(), 1);
        assertTrue(route.get(0).y() > 90);
    }

    @Test
    public void aRobotOverTheCentreLineGetsNoRoute() {
        Pose start = new Pose(Field.SIZE_IN / 2 - 3, 30, 0);
        assertTrue(BallPicker.route(start, Arrays.asList(ball(100, 30), ball(110, 40)), Alliance.BLUE, 4).isEmpty());
    }

    @Test
    public void nearTheCentreLineEveryTargetStaysOnOurHalf() {
        Pose start = new Pose(Field.SIZE_IN / 2 + 1, 30, Math.PI / 2);
        List<FloorBall> balls = Arrays.asList(ball(Field.SIZE_IN / 2 + 3, 60), ball(Field.SIZE_IN / 2 + 8, 45),
                ball(Field.SIZE_IN / 2 + 3, 20));
        List<Pose> route = BallPicker.route(start, balls, Alliance.BLUE, 3);
        assertFalse(route.isEmpty());
        for (Pose p : route) {
            assertTrue(p.x() >= Field.SIZE_IN / 2);
        }
    }

    @Test
    public void aBallWhoseTargetPutsTheRobotInTheHiveFrameIsNotPicked() {
        // Ball 3 in past the frame's right edge: the robot centre stops 8.3 - 3 = 5.3 in beyond it, so the 9.70 in
        // front bumper reaches 1.4 in into the frame.
        Pose start = new Pose(115, 70, Math.PI);
        List<Pose> route = BallPicker.route(start, Collections.singletonList(ball(Field.FRAME_MAX_X + 3, 70)),
                Alliance.BLUE, 4);
        assertTrue(route.isEmpty());
    }

    @Test
    public void picksAtMostMaxBallsAndPrefersMoreBalls() {
        Pose start = new Pose(110, 30, Math.toRadians(90));
        List<FloorBall> balls = Arrays.asList(ball(110, 50), ball(120, 50), ball(125, 40), ball(115, 20),
                ball(105, 15));
        assertEquals(4, BallPicker.route(start, balls, Alliance.BLUE, 4).size());
        assertEquals(2, BallPicker.route(start, balls, Alliance.BLUE, 2).size());
        BallPicker.MAX_BALLS = 3;
        assertEquals(3, BallPicker.route(start, balls, Alliance.BLUE, 4).size());
    }

    @Test
    public void bestOrderIsTheShortestOfAllOrders() {
        Pose start = new Pose(110, 30, 0);
        List<FloorBall> balls = Arrays.asList(ball(130, 20), ball(115, 15), ball(125, 35));
        List<Pose> best = BallPicker.route(start, balls, Alliance.BLUE, 3);
        assertEquals(3, best.size());
        double bestLength = pathLength(start, best);
        int[][] orders = {{0, 1, 2}, {0, 2, 1}, {1, 0, 2}, {1, 2, 0}, {2, 0, 1}, {2, 1, 0}};
        for (int[] order : orders) {
            List<FloorBall> ordered = new ArrayList<>();
            for (int i : order) {
                ordered.add(balls.get(i));
            }
            List<Pose> fixed = BallPicker.targets(start, ordered);
            assertTrue(bestLength <= pathLength(start, fixed) + EPS);
        }
    }

    @Test
    public void noBallsNoRoute() {
        assertTrue(BallPicker.route(new Pose(110, 30, 0), Collections.<FloorBall>emptyList(), Alliance.BLUE, 4)
                .isEmpty());
    }
}
