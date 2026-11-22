package org.firstinspires.ftc.teamcode.vision;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

public class BallGeometryTest {

    private static final double EPS = 1e-6;
    private double[] saved;

    @Before
    public void setUp() {
        saved = new double[] {BallGeometry.CAM_FORWARD_IN, BallGeometry.CAM_LEFT_IN, BallGeometry.CAM_HEIGHT_IN,
                BallGeometry.CAM_PITCH_DOWN_DEG, BallGeometry.BALL_RADIUS_IN, BallGeometry.MAX_RANGE_IN};
        BallGeometry.CAM_FORWARD_IN = 5.57;
        BallGeometry.CAM_LEFT_IN = 0;
        BallGeometry.CAM_HEIGHT_IN = 7.97;
        BallGeometry.CAM_PITCH_DOWN_DEG = 11.0;
        BallGeometry.BALL_RADIUS_IN = 1.4;
        BallGeometry.MAX_RANGE_IN = 72;
    }

    @After
    public void tearDown() {
        BallGeometry.CAM_FORWARD_IN = saved[0];
        BallGeometry.CAM_LEFT_IN = saved[1];
        BallGeometry.CAM_HEIGHT_IN = saved[2];
        BallGeometry.CAM_PITCH_DOWN_DEG = saved[3];
        BallGeometry.BALL_RADIUS_IN = saved[4];
        BallGeometry.MAX_RANGE_IN = saved[5];
    }

    @Test
    public void crosshairBallIsStraightAheadWhereThePitchedRayMeetsTheBallPlane() {
        FloorBall ball = BallGeometry.toField(0, 0, new Pose(0, 0, 0));
        assertNotNull(ball);
        double drop = 7.97 - 1.4;
        assertEquals(5.57 + drop / Math.tan(Math.toRadians(11)), ball.x, EPS);
        assertEquals(0, ball.y, EPS);
    }

    @Test
    public void positiveTxIsToTheRight() {
        FloorBall ball = BallGeometry.toField(10, 0, new Pose(0, 0, 0));
        assertNotNull(ball);
        // Ray in the camera frame (x fwd, y left, z up) = (1, -tan tx, tan ty), then pitched down 11 deg.
        double p = Math.toRadians(11);
        double dx = Math.cos(p);
        double dy = -Math.tan(Math.toRadians(10));
        double dz = -Math.sin(p);
        double s = (7.97 - 1.4) / -dz;
        assertEquals(5.57 + s * dx, ball.x, EPS);
        assertEquals(s * dy, ball.y, EPS);
    }

    @Test
    public void negativeTyIsCloser() {
        FloorBall low = BallGeometry.toField(0, -10, new Pose(0, 0, 0));
        FloorBall mid = BallGeometry.toField(0, 0, new Pose(0, 0, 0));
        assertNotNull(low);
        assertNotNull(mid);
        double p = Math.toRadians(11);
        double t = Math.tan(Math.toRadians(-10));
        double dx = Math.cos(p) + t * Math.sin(p);
        double dz = -Math.sin(p) + t * Math.cos(p);
        assertEquals(5.57 + (7.97 - 1.4) / -dz * dx, low.x, EPS);
        assertEquals(true, low.x < mid.x);
    }

    @Test
    public void robotPoseMovesAndTurnsTheBall() {
        FloorBall ahead = BallGeometry.toField(0, 0, new Pose(0, 0, 0));
        FloorBall turned = BallGeometry.toField(0, 0, new Pose(100, 50, Math.toRadians(90)));
        assertNotNull(turned);
        assertEquals(100, turned.x, EPS);
        assertEquals(50 + ahead.x, turned.y, EPS);
    }

    @Test
    public void rayMustBeMoreThanOneDegreeBelowLevel() {
        double savedRange = BallGeometry.MAX_RANGE_IN;
        try {
            // Raise the range limit so only the angle rule applies (1.1 deg down lands ~300 in away).
            BallGeometry.MAX_RANGE_IN = 1000;
            double pitch = BallGeometry.CAM_PITCH_DOWN_DEG;
            assertNotNull("1.1 deg down", BallGeometry.toField(0, pitch - 1.1, new Pose(0, 0, 0)));
            assertNull("0.9 deg down", BallGeometry.toField(0, pitch - 0.9, new Pose(0, 0, 0)));
        } finally {
            BallGeometry.MAX_RANGE_IN = savedRange;
        }
    }

    @Test
    public void maxRangeAcceptsSeventyInchesAndRejectsSeventyFour() {
        double drop = BallGeometry.CAM_HEIGHT_IN - BallGeometry.BALL_RADIUS_IN;
        double pitch = BallGeometry.CAM_PITCH_DOWN_DEG;
        // Ground distance from the lens at tx = 0 is drop / tan(down), so down = atan(drop / distance).
        double tyNear = pitch - Math.toDegrees(Math.atan(drop / 70));
        double tyFar = pitch - Math.toDegrees(Math.atan(drop / 74));
        assertNotNull("70 in", BallGeometry.toField(0, tyNear, new Pose(0, 0, 0)));
        assertNull("74 in", BallGeometry.toField(0, tyFar, new Pose(0, 0, 0)));
    }

    @Test
    public void lateralOffsetRotatesWithTheRobotHeading() {
        FloorBall flat = BallGeometry.toField(10, 0, new Pose(0, 0, 0));
        assertNotNull(flat);
        // Robot frame: f = forward, l = left. At heading 0 the field axes match the robot frame.
        double f = flat.x;
        double l = flat.y;
        double h = Math.PI / 2;
        FloorBall turned = BallGeometry.toField(10, 0, new Pose(100, 50, h));
        assertNotNull(turned);
        assertEquals(100 + f * Math.cos(h) - l * Math.sin(h), turned.x, 1e-6);
        assertEquals(50 + f * Math.sin(h) + l * Math.cos(h), turned.y, 1e-6);
        assertTrue("ball is to the right, so larger field x", turned.x > 100);
        assertTrue("ball is ahead, so larger field y", turned.y > 50);
    }

    @Test
    public void crosshairBallIsAboutThirtyNineInchesAhead() {
        FloorBall ball = BallGeometry.toField(0, 0, new Pose(0, 0, 0));
        assertNotNull(ball);
        assertEquals(39.37, ball.x, 0.02);
        assertEquals(0, ball.y, EPS);
    }

    @Test
    public void raysAtOrAboveTheHorizonOrTooFarAreRejected() {
        assertNull("11 deg up = level", BallGeometry.toField(0, 11, new Pose(0, 0, 0)));
        assertNull("above the horizon", BallGeometry.toField(0, 20, new Pose(0, 0, 0)));
        BallGeometry.MAX_RANGE_IN = 20;
        assertNull("past the max range", BallGeometry.toField(0, 0, new Pose(0, 0, 0)));
        assertNull(BallGeometry.toField(Double.NaN, 0, new Pose(0, 0, 0)));
    }

    @Test
    public void calibratedPitchPutsTheBallAtTheMeasuredDistance() {
        // A ball seen at ty = -4 straight ahead, really 30 in ahead of the lens: with the pitch the calibration
        // gives, toField puts it exactly there.
        double pitch = BallGeometry.pitchForDistance(-4, 30);
        BallGeometry.CAM_PITCH_DOWN_DEG = pitch;
        FloorBall ball = BallGeometry.toField(0, -4, new Pose(0, 0, 0));
        assertNotNull(ball);
        assertEquals(BallGeometry.CAM_FORWARD_IN + 30, ball.x, EPS);
        assertEquals(0, ball.y, EPS);
    }

    @Test
    public void toAnglesIsTheInverseOfToField() {
        BallGeometry.CAM_LEFT_IN = 0.7;
        Pose[] poses = {new Pose(0, 0, 0), new Pose(110, 30, Math.PI / 2), new Pose(92, 25, Math.toRadians(-37))};
        double[][] angles = {{0, -5}, {12, -9}, {-20, -3}, {25, -15}, {-3, 4}};
        for (Pose pose : poses) {
            for (double[] a : angles) {
                FloorBall ball = BallGeometry.toField(a[0], a[1], pose);
                assertNotNull(ball);
                double[] back = BallGeometry.toAngles(ball, pose);
                assertNotNull(back);
                assertEquals(a[0], back[0], 1e-9);
                assertEquals(a[1], back[1], 1e-9);
            }
        }
    }

    @Test
    public void aBallBehindTheLensHasNoAngles() {
        assertNull(BallGeometry.toAngles(new FloorBall(-10, 0), new Pose(0, 0, 0)));
        assertNull(BallGeometry.toAngles(new FloorBall(0, 30), new Pose(0, 0, 0)));
    }
}
