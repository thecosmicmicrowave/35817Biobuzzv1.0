package org.firstinspires.ftc.teamcode.commands;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.CompoundPath;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.Piecewise;

import org.firstinspires.ftc.teamcode.field.FieldObstacles;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.vision.BallCurve;
import org.firstinspires.ftc.teamcode.vision.BallPicker;
import org.firstinspires.ftc.teamcode.vision.BallPlan;
import org.firstinspires.ftc.teamcode.vision.FakeBallFinder;
import org.firstinspires.ftc.teamcode.vision.FloorBall;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;

public class FloorCommandsTest {

    private static final double EPS = 1e-6;

    private double[] savedObstacles;

    @Before
    public void setUp() {
        Scheduler.reset();
        savedObstacles = FieldObstacles.openFloor(); // open floor: these tests are about the commands
    }

    @After
    public void tearDown() {
        Scheduler.reset();
        FieldObstacles.restore(savedObstacles);
    }

    @Test
    public void aBallUnderTheHiveIsTakenAfterADetourRoundTheRail() {
        FieldObstacles.useDefaults();
        Pose start = new Pose(114.4942, 21.764, Math.PI);
        List<FloorBall> seen = Collections.singletonList(new FloorBall(84, 60));
        List<FloorBall> none = Collections.emptyList();
        BallPlan direct = BallPicker.plan(start, seen, none, Alliance.BLUE, 4);
        assertTrue("no direct plan", direct.isEmpty());
        FloorCommands.Detour detour = FloorCommands.detour(start, seen, none, Alliance.BLUE, 4, direct);
        assertNotNull("a detour", detour);
        assertEquals(1, detour.plan.covered().size());
        // The turn at the start is clear; the legs (at the detour heading) stay off the rails, flowers and walls.
        double h = detour.end.heading();
        assertTrue(BallPicker.turnClear(start.x(), start.y(), start.heading(), h));
        double x = start.x();
        double y = start.y();
        for (double[] p : detour.legs) {
            for (int s = 0; s <= 200; s++) {
                double t = s / 200.0;
                double px = x + (p[0] - x) * t;
                double py = y + (p[1] - y) * t;
                assertTrue(Field.insideWalls(px, py, h, 0));
                assertTrue(Field.clearOfObstacles(px, py, h));
            }
            x = p[0];
            y = p[1];
        }
    }

    @Test
    public void noDetourWhenThePlanFromHereTakesEveryBall() {
        FieldObstacles.useDefaults();
        Pose start = new Pose(114.4942, 21.764, Math.PI);
        List<FloorBall> seen = Collections.singletonList(new FloorBall(100, 22));
        List<FloorBall> none = Collections.emptyList();
        BallPlan direct = BallPicker.plan(start, seen, none, Alliance.BLUE, 4);
        assertEquals(1, direct.covered().size());
        assertNull(FloorCommands.detour(start, seen, none, Alliance.BLUE, 4, direct));
    }

    @Test
    public void thePedroPathIsTheCurveThroughEveryBallWithTheIntakeLeading() {
        Pose start = new Pose(110, 30, 0);
        List<FloorBall> ordered = Arrays.asList(new FloorBall(125, 25), new FloorBall(132, 40));
        BallCurve curve = BallPicker.curve(start, ordered);
        Path path = FloorCommands.path(curve);
        assertEquals(110, path.get(0).x(), EPS);
        assertEquals(30, path.get(0).y(), EPS);
        assertEquals(0, Math.sin(path.get(0).heading()), EPS);
        assertEquals(curve.end().x(), path.endPose().x(), EPS);
        assertEquals(curve.end().y(), path.endPose().y(), EPS);
        assertEquals(Math.sin(curve.end().heading()), Math.sin(path.endPose().heading()), EPS);
        assertEquals(Math.cos(curve.end().heading()), Math.cos(path.endPose().heading()), EPS);
        // Pedro's path is our curve exactly: each Bezier child, mapped to its share of the compound's t.
        List<Piecewise.Segment<Path>> segments = ((CompoundPath) path).segments();
        assertEquals(curve.segmentCount(), segments.size());
        for (int seg = 0; seg < segments.size(); seg++) {
            double t0 = segments.get(seg).startT();
            double t1 = seg + 1 < segments.size() ? segments.get(seg + 1).startT() : 1;
            for (double u : new double[] {0.25, 0.5, 0.75}) {
                Pose p = path.get(t0 + u * (t1 - t0));
                double[] q = curve.point(seg, u);
                double h = curve.heading(seg, u);
                String at = "segment " + seg + " u " + u;
                assertEquals(at, q[0], p.x(), 1e-6);
                assertEquals(at, q[1], p.y(), 1e-6);
                assertEquals(at, 0, Math.atan2(Math.sin(p.heading() - h), Math.cos(p.heading() - h)), 1e-6);
            }
        }
    }

    @Test
    public void anEmptyCurveEndsAtOnce() {
        Command none = FloorCommands.drive(null, BallPlan.EMPTY);
        none.schedule();
        Scheduler.execute();
        assertFalse(Scheduler.isScheduled(none));
    }

    @Test
    public void planRoutesBallsOnOurHalfAndRecordsThem() {
        Pose start = new Pose(110, 30, 0);
        FakeBallFinder finder = new FakeBallFinder();
        finder.balls.add(new FloorBall(122, 30));
        BallPlan curve = FloorCommands.plan(start, finder, Alliance.BLUE, 4);
        assertFalse(curve.isEmpty());
        assertSame(start, finder.lastPose);
        assertEquals(1, FloorCommands.lastSeen().size());
        assertEquals(curve.aims(), FloorCommands.lastRoute());
        assertEquals(122, FloorCommands.lastRoute().get(0).x(), EPS);
        assertEquals(30, FloorCommands.lastRoute().get(0).y(), EPS);
        assertEquals(curve.samples(), FloorCommands.lastPathPoints());
        assertEquals(1, FloorCommands.lastCovered().size());
        assertEquals(122, FloorCommands.lastCovered().get(0).x, EPS);
        // The run ends with the front bumper END_PAST_IN past the ball, 12 - 9.7 + 3 = 5.3 in on: samples 1 in apart.
        assertTrue(FloorCommands.lastPathPoints().size() > 4);
        assertEquals(122 - 9.7 + 3, FloorCommands.lastPathPoints().get(FloorCommands.lastPathPoints().size() - 1)
                .x(), 0.5);
        assertTrue("plan ms " + FloorCommands.lastPlanMs(), FloorCommands.lastPlanMs() >= 0
                && FloorCommands.lastPlanMs() < 1000);
    }

    @Test
    public void planOfANullLookIsEmpty() {
        FakeBallFinder finder = new FakeBallFinder();
        finder.returnNull = true;
        assertTrue(FloorCommands.plan(new Pose(110, 30, 0), finder, Alliance.BLUE, 4).isEmpty());
        assertTrue(FloorCommands.lastRoute().isEmpty());
        assertTrue(FloorCommands.lastPathPoints().isEmpty());
    }

    @Test
    public void planOfAThrowingLookIsEmpty() {
        FakeBallFinder finder = new FakeBallFinder();
        finder.balls.add(new FloorBall(130, 30));
        finder.throwOnLook = true;
        assertTrue(FloorCommands.plan(new Pose(110, 30, 0), finder, Alliance.BLUE, 4).isEmpty());
        assertTrue(FloorCommands.lastSeen().isEmpty());
        assertTrue(FloorCommands.lastRoute().isEmpty());
        assertTrue(FloorCommands.lastPathPoints().isEmpty());
    }

    @Test
    public void theCameraViewFilterKeepsOnlyBallsInTheConeAndRange() {
        Pose robot = new Pose(110, 30, 0);
        FakeBallFinder finder = new FakeBallFinder();
        finder.balls.add(new FloorBall(130, 30));  // dead ahead, 14 in
        finder.balls.add(new FloorBall(118, 45));  // 62 deg off
        finder.balls.add(new FloorBall(125, 30));  // 9.4 in from the lens: too close
        finder.balls.add(new FloorBall(60, 30));   // behind
        finder.balls.add(new FloorBall(200, 30));  // beyond MAX_RANGE_IN
        assertEquals(5, finder.look(robot).size());
        finder.cameraView = true;
        List<FloorBall> seen = finder.look(robot);
        assertEquals(1, seen.size());
        assertEquals(130, seen.get(0).x, EPS);
    }

    @Test
    public void stoppedNeedsTheTurnRateLowToo() {
        assertTrue(FloorCommands.stopped(new Velocity(0.5, 0, 0)));
        assertTrue(FloorCommands.stopped(new Velocity(0, 0, Math.toRadians(3))));
        assertFalse(FloorCommands.stopped(new Velocity(0, 0, Math.toRadians(30))));
        assertFalse(FloorCommands.stopped(new Velocity(2, 0, 0)));
    }

    @Test
    public void scanAndSettleDefaults() {
        assertEquals(25, FloorCommands.SCAN_LEFT_DEG, 1e-9);
        assertEquals(45, FloorCommands.SCAN_RIGHT_DEG, 1e-9);
        assertEquals(5, FloorCommands.STOP_TURN_DEG_S, 1e-9);
        assertEquals(500, FloorCommands.REPLAN_MIN_MS, 1e-9);
        assertEquals(2, FloorCommands.MAX_REPLANS);
        // The sweep stays under the blur limit, so its frames are used.
        assertTrue(FloorCommands.SWEEP_MAX_DEG_S < org.firstinspires.ftc.teamcode.vision.BallTracker.MAX_LOOK_TURN_DEG_S);
    }

    @Test
    public void theSweepHeadingMovesAtTheCappedRateTheShortWay() {
        double rate = 75;
        assertEquals(0, FloorCommands.rampHeading(0, Math.toRadians(30), 0, rate), 1e-9);
        assertEquals(Math.toRadians(15), FloorCommands.rampHeading(0, Math.toRadians(30), 0.2, rate), 1e-9);
        assertEquals(Math.toRadians(30), FloorCommands.rampHeading(0, Math.toRadians(30), 1, rate), 1e-9);
        assertEquals(Math.toRadians(-15), FloorCommands.rampHeading(0, Math.toRadians(-60), 0.2, rate), 1e-9);
        // Across the wrap: 170 to -170 is 20 deg left, not 340 right.
        double h = FloorCommands.rampHeading(Math.toRadians(170), Math.toRadians(-170), 0.1, rate);
        assertEquals(177.5, Math.toDegrees(h), 1e-9);
    }

    @Test
    public void planRecordsWhyEachSeenBallIsNotTaken() {
        FakeBallFinder finder = new FakeBallFinder();
        finder.balls.add(new FloorBall(110, 50));
        finder.balls.add(new FloorBall(40, 50));
        FloorCommands.plan(new Pose(110, 20, Math.PI / 2), finder, Alliance.BLUE, 4);
        assertEquals(2, FloorCommands.lastReasons().size());
        assertEquals("", FloorCommands.lastReasons().get(0));
        assertEquals(BallPicker.WHY_OTHER_HALF, FloorCommands.lastReasons().get(1));
    }

    @Test
    public void planRecordsEveryStage() {
        FakeBallFinder finder = new FakeBallFinder();
        finder.balls.add(new FloorBall(105, 50));
        finder.balls.add(new FloorBall(105, 58));
        finder.balls.add(new FloorBall(128, 40));
        finder.balls.add(new FloorBall(128, 48));
        BallPlan plan = FloorCommands.plan(new Pose(115, 20, Math.PI / 2), finder, Alliance.BLUE, 4);
        assertEquals(2, plan.stageCount());
        assertEquals(plan.stages(), FloorCommands.lastStages());
        assertEquals(4, FloorCommands.lastCovered().size());
    }

    @Test
    public void planWithNoBallsIsEmpty() {
        assertTrue(FloorCommands.plan(new Pose(110, 30, 0), new FakeBallFinder(), Alliance.BLUE, 4).isEmpty());
    }

    @Test
    public void aPlanRecordsTheNectarAndThatItKeptBallsOut() {
        Pose start = new Pose(110, 30, Math.PI / 2);
        FloorBall pollen = new FloorBall(110, 56);
        FloorBall other = new FloorBall(126, 70);
        // Right beside the first pollen: it cannot be taken without coming too close.
        List<FloorBall> nectar = Arrays.asList(new FloorBall(113.4, 56));
        FloorCommands.plan(start, Arrays.asList(pollen, other), nectar, 1, Alliance.BLUE, 4);
        assertEquals(1, FloorCommands.lastNectar().size());
        assertEquals(BallPicker.WHY_NECTAR, FloorCommands.lastReasons().get(0));
        assertTrue(FloorCommands.lastNectarNote(), FloorCommands.lastNectarNote().startsWith("1 nectar seen: it keeps"));
        FloorCommands.plan(start, Arrays.asList(pollen, other), java.util.Collections.<FloorBall>emptyList(), 1,
                Alliance.BLUE, 4);
        assertTrue(FloorCommands.lastNectar().isEmpty());
        assertEquals("", FloorCommands.lastNectarNote());
    }
}
