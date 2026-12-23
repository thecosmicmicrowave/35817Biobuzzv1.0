package org.firstinspires.ftc.teamcode.pedro;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import com.pedropathing.drivetrain.DrivePowers;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

public class LimitedMecanumTest {

    private static final double EPS = 1e-9;

    private double savedKp;

    @Before
    public void setUp() {
        savedKp = LimitedMecanum.BRAKE_KP;
        LimitedMecanum.BRAKE_KP = 0.05;
    }

    @After
    public void tearDown() {
        LimitedMecanum.BRAKE_KP = savedKp;
    }

    @Test
    public void underTheLimitThePathPowersAreUnchanged() {
        DrivePowers path = new DrivePowers(0.5, 0.1, 0.2);
        assertSame(path, LimitedMecanum.blendBrake(path, 30, 0, 0, 40));
    }

    @Test
    public void slightlyOverTheLimitMostlyKeepsThePath() {
        // Driving forward (heading 0, +x) at 42 in/s with a 40 in/s limit: 2 in/s over = 10% brake.
        DrivePowers out = LimitedMecanum.blendBrake(new DrivePowers(0.5, 0.2, 0.3), 42, 0, 0, 40);
        assertEquals(0.5 * 0.9 - 0.1, out.forward(), EPS);
        assertEquals(0.2 * 0.9, out.strafe(), EPS);
        assertEquals(0.3, out.turn(), EPS);
    }

    @Test
    public void farOverTheLimitIsAllBrake() {
        DrivePowers out = LimitedMecanum.blendBrake(new DrivePowers(0.5, 0.2, 0.3), 0, 80, Math.PI / 2, 40);
        assertEquals(-1.0, out.forward(), EPS);
        assertEquals(0.0, out.strafe(), EPS);
        assertEquals(0.3, out.turn(), EPS);
    }

    @Test
    public void theBrakeGrowsSmoothlyWithSpeedSoThereIsNoOnOffFlip() {
        DrivePowers path = new DrivePowers(0.6, 0, 0);
        double last = LimitedMecanum.blendBrake(path, 40, 0, 0, 40).forward();
        for (double speed = 40.5; speed <= 50; speed += 0.5) {
            double forward = LimitedMecanum.blendBrake(path, speed, 0, 0, 40).forward();
            assertTrue("forward power drops a little per 0.5 in/s", last - forward < 0.05 + EPS);
            assertTrue(forward < last);
            last = forward;
        }
    }
}
