package org.firstinspires.ftc.teamcode.commands;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.CompoundPath;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.Piecewise;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.vision.BallCurve;
import org.firstinspires.ftc.teamcode.vision.BallPicker;
import org.firstinspires.ftc.teamcode.vision.FakeBallFinder;
import org.firstinspires.ftc.teamcode.vision.FloorBall;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.Arrays;
import java.util.List;

public class FloorCommandsTest {

    private static final double EPS = 1e-6;

    @Before
    public void setUp() {
        Scheduler.reset();
    }

    @After
    public void tearDown() {
        Scheduler.reset();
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
        Command none = FloorCommands.drive(null, BallCurve.EMPTY);
        none.schedule();
        Scheduler.execute();
        assertFalse(Scheduler.isScheduled(none));
    }

    @Test
    public void planRoutesBallsOnOurHalfAndRecordsThem() {
        Pose start = new Pose(110, 30, 0);
        FakeBallFinder finder = new FakeBallFinder();
        finder.balls.add(new FloorBall(122, 30));
        BallCurve curve = FloorCommands.plan(start, finder, Alliance.BLUE, 4);
        assertFalse(curve.isEmpty());
        assertSame(start, finder.lastPose);
        assertEquals(1, FloorCommands.lastSeen().size());
        assertEquals(curve.aims(), FloorCommands.lastRoute());
        assertEquals(122, FloorCommands.lastRoute().get(0).x(), EPS);
        assertEquals(30, FloorCommands.lastRoute().get(0).y(), EPS);
        assertEquals(curve.samples(), FloorCommands.lastPathPoints());
        assertEquals(1, FloorCommands.lastCovered().size());
        assertEquals(122, FloorCommands.lastCovered().get(0).x, EPS);
        assertTrue(FloorCommands.lastPathPoints().size() > 20);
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
    public void planWithNoBallsIsEmpty() {
        assertTrue(FloorCommands.plan(new Pose(110, 30, 0), new FakeBallFinder(), Alliance.BLUE, 4).isEmpty());
    }
}
