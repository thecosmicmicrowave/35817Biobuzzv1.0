package org.firstinspires.ftc.teamcode.autos;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.field.FieldObstacles;
import org.firstinspires.ftc.teamcode.commands.FloorCommandsAccess;
import org.firstinspires.ftc.teamcode.util.MathUtil;
import org.firstinspires.ftc.teamcode.vision.BallPicker;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.Arrays;
import java.util.List;

/**
 * Quality Control Vision: the turn on the way to point2, and the drive back to the start pose from wherever the floor
 * pickup ended (FloorCommands.driveAround: legs around the rails and flower, one turn to 270 where it is clear), checked
 * from several plausible end poses, some under the hive.
 */
public class QualityControlVisionRouteTest {

    private static final int SAMPLES = 500;

    /** Where a pickup from point2 could plausibly end (blue); the last three are under the hive. */
    private static final Pose[] PICKUP_ENDS = {
            new Pose(114.4942, 21.764, Math.PI),
            new Pose(127.1503, 21.9331, Math.PI),
            new Pose(110, 35, Math.toRadians(150)),
            new Pose(105, 24, Math.toRadians(180)),
            new Pose(120, 40, Math.toRadians(120)),
            new Pose(82, 60, Math.toRadians(90)),
            new Pose(80, 75, Math.toRadians(90)),
            new Pose(80, 85, Math.toRadians(270)),
    };

    private double[] savedObstacles;

    @Before
    public void setUp() {
        savedObstacles = FieldObstacles.save();
        FieldObstacles.useDefaults();
    }

    @After
    public void tearDown() {
        FieldObstacles.restore(savedObstacles);
    }

    private static double wrap(double angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }

    @Test
    public void theTurnToPoint2IsAQuarterTurnTo180() {
        Path path = new QualityControlVisionRoute.Blue().tovision();
        assertEquals("first half faces 270", 0, wrap(path.get(0.25).heading() - Math.toRadians(270)), 1e-3);
        assertEquals("ends facing 180", 0, wrap(path.endPose().heading() - Math.PI), 1e-3);
        double turned = 0;
        double last = path.get(0).heading();
        for (int s = 1; s <= SAMPLES; s++) {
            double heading = path.get((double) s / SAMPLES).heading();
            turned += wrap(heading - last);
            last = heading;
        }
        assertEquals("turns 90 degrees clockwise, not 270 the long way", -90, Math.toDegrees(turned), 1);
    }

    @Test
    public void theDriveBackToStartGoesAroundTheRailAndFlowerFromEveryEndPose() {
        Pose start = StartPose.of(new QualityControlVisionRoute.Blue());
        for (Pose from : PICKUP_ENDS) {
            FloorCommandsAccess.Plan plan = FloorCommandsAccess.around(from, start, Alliance.BLUE);
            assertNotNull("a route from " + from, plan);
            assertTrue("the turn at " + Arrays.toString(plan.turn) + " from " + from,
                    BallPicker.turnClear(plan.turn[0], plan.turn[1], from.heading(), start.heading()));
            if (plan.after.isEmpty()) {
                assertEquals(start.x(), plan.turn[0], 1e-9);
                assertEquals(start.y(), plan.turn[1], 1e-9);
            } else {
                double[] last = plan.after.get(plan.after.size() - 1);
                assertEquals(start.x(), last[0], 1e-9);
                assertEquals(start.y(), last[1], 1e-9);
            }
            assertLegsClear(from, from.x(), from.y(), plan.before, from.heading());
            assertLegsClear(from, plan.turn[0], plan.turn[1], plan.after, start.heading());
        }
    }

    @Test
    public void theSecondScanSpotIsClearAndTheRobotCanTurnRoundThere() {
        QualityControlVisionRoute route = new QualityControlVisionRoute.Blue();
        Pose wall = route.scan2Pose();
        Pose hive = route.scan2UnderHivePose();
        for (Pose p : new Pose[] {wall, hive}) {
            assertTrue("walls at " + p, Field.insideWalls(p.x(), p.y(), p.heading(), 0));
            assertTrue("rails and flowers at " + p, Field.clearOfObstacles(p.x(), p.y(), p.heading()));
        }
        assertTrue("turn 270 to 90", BallPicker.turnClear(wall.x(), wall.y(), wall.heading(), hive.heading()));
        // Reached around the flower from point2 and from where a pickup there might end.
        Pose point2 = new Pose(114.4942, 21.764, Math.PI);
        for (Pose from : new Pose[] {point2, PICKUP_ENDS[2], PICKUP_ENDS[4]}) {
            FloorCommandsAccess.Plan plan = FloorCommandsAccess.around(from, wall, Alliance.BLUE);
            assertNotNull("to the second spot from " + from, plan);
            assertLegsClear(from, from.x(), from.y(), plan.before, from.heading());
            assertLegsClear(from, plan.turn[0], plan.turn[1], plan.after, wall.heading());
        }
    }

    @Test
    public void theCornerLookTurnsLeftAtPoint2AndIsReachedFromEveryEndPose() {
        QualityControlVisionRoute route = new QualityControlVisionRoute.Blue();
        Pose corner = route.cornerLookPose();
        Pose point2 = new Pose(114.4942, 21.764, Math.PI);
        assertEquals(point2.x(), corner.x(), 1e-9);
        assertEquals(point2.y(), corner.y(), 1e-9);
        // 135 deg left of 180: the short way round is the left turn.
        assertEquals(Math.toRadians(135), MathUtil.wrapRadians(corner.heading() - point2.heading()), 1e-9);
        assertTrue(Field.insideWalls(corner.x(), corner.y(), corner.heading(), 0));
        assertTrue(Field.clearOfObstacles(corner.x(), corner.y(), corner.heading()));
        assertTrue(BallPicker.turnClear(point2.x(), point2.y(), point2.heading(), corner.heading()));
        for (Pose from : PICKUP_ENDS) {
            FloorCommandsAccess.Plan plan = FloorCommandsAccess.around(from, corner, Alliance.BLUE);
            assertNotNull("to the corner look from " + from, plan);
            assertLegsClear(from, from.x(), from.y(), plan.before, from.heading());
            assertLegsClear(from, plan.turn[0], plan.turn[1], plan.after, corner.heading());
        }
        // And on from there to the second spot.
        assertNotNull(FloorCommandsAccess.around(corner, route.scan2Pose(), Alliance.BLUE));
    }

    private static void assertLegsClear(Pose from, double x, double y, List<double[]> legs, double h) {
        for (double[] p : legs) {
            for (int s = 0; s <= SAMPLES; s++) {
                double t = (double) s / SAMPLES;
                double px = x + (p[0] - x) * t;
                double py = y + (p[1] - y) * t;
                String what = "from " + from + " at (" + px + ", " + py + ")";
                assertTrue(what + ": past a wall", Field.insideWalls(px, py, h, 0));
                assertTrue(what + ": on a rail or a flower", Field.clearOfObstacles(px, py, h));
            }
            x = p[0];
            y = p[1];
        }
    }
}
