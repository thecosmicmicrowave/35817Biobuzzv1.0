package org.firstinspires.ftc.teamcode.commands;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.field.Alliance;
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

    @Before
    public void setUp() {
        Scheduler.reset();
    }

    @After
    public void tearDown() {
        Scheduler.reset();
    }

    @Test
    public void legsChainFromTheRobotThroughEveryTarget() {
        Pose start = new Pose(110, 30, 0);
        List<Pose> route = Arrays.asList(new Pose(120, 30, 0), new Pose(120, 45, Math.toRadians(90)));
        List<Path> legs = FloorCommands.legs(start, route);
        assertEquals(2, legs.size());
        assertEquals(110, legs.get(0).get(0).x(), EPS);
        assertEquals(30, legs.get(0).get(0).y(), EPS);
        assertEquals(120, legs.get(0).endPose().x(), EPS);
        assertEquals(120, legs.get(1).get(0).x(), EPS);
        assertEquals(30, legs.get(1).get(0).y(), EPS);
        assertEquals(45, legs.get(1).endPose().y(), EPS);
    }

    @Test
    public void anEmptyRouteEndsAtOnce() {
        Command none = FloorCommands.drive(null, new Pose(110, 30, 0), Collections.<Pose>emptyList());
        none.schedule();
        Scheduler.execute();
        assertFalse(Scheduler.isScheduled(none));
    }

    @Test
    public void planRoutesBallsOnOurHalfAndRecordsThem() {
        Pose start = new Pose(110, 30, 0);
        FakeBallFinder finder = new FakeBallFinder();
        finder.balls.add(new FloorBall(130, 30));
        List<Pose> route = FloorCommands.plan(start, finder, Alliance.BLUE, 4);
        assertFalse(route.isEmpty());
        assertSame(start, finder.lastPose);
        assertEquals(1, FloorCommands.lastSeen().size());
        assertEquals(route, FloorCommands.lastRoute());
    }

    @Test
    public void planOfANullLookIsEmpty() {
        FakeBallFinder finder = new FakeBallFinder();
        finder.returnNull = true;
        assertTrue(FloorCommands.plan(new Pose(110, 30, 0), finder, Alliance.BLUE, 4).isEmpty());
        assertTrue(FloorCommands.lastRoute().isEmpty());
    }

    @Test
    public void planOfAThrowingLookIsEmpty() {
        FakeBallFinder finder = new FakeBallFinder();
        finder.balls.add(new FloorBall(130, 30));
        finder.throwOnLook = true;
        assertTrue(FloorCommands.plan(new Pose(110, 30, 0), finder, Alliance.BLUE, 4).isEmpty());
        assertTrue(FloorCommands.lastSeen().isEmpty());
        assertTrue(FloorCommands.lastRoute().isEmpty());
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
