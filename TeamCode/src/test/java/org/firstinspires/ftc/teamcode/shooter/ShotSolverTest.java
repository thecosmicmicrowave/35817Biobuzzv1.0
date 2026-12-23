package org.firstinspires.ftc.teamcode.shooter;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Before;
import org.junit.Test;

public class ShotSolverTest {

    private static final double EPS = 1e-9;
    private static final double FLIGHT_S = 0.5;
    private static final double OFFSET = ShotSolver.TURRET_OFFSET_FORWARD_IN;

    private ShotSolver solver;

    @Before
    public void setUp() {
        ShotSolver.SHOOT_ON_MOVE = true;
        ShotSolver.DECEL_ONLY = false;
        ShotSolver.SIMPLE_LEAD = false;
        ShotSolver.RELEASE_LATENCY_S = 0.15;
        ShotSolver.LEAD_GAIN = 1.0;
        ShotSolver.ACCEL_SMOOTHING = 1.0;
        ShotSolver.VELOCITY_SMOOTHING = 1.0;
        ShotSolver.BRAKE_DETECT_IN_S = 5;
        ShotSolver.BRAKE_DETECT_LOOPS = 2;
        ShotSolver.BRAKE_VELOCITY_SMOOTHING = 1.0;
        ShotSolver.BRAKE_ACCEL_SMOOTHING = 1.0;
        ShotSolver.MAX_ACCEL_IN_S2 = 1000;
        ShotSolver.MIN_SPEED_IN_S = 3;
        ShotSolver.MIN_OMEGA_RAD_S = 0.35;
        ShotSolver.RATE_SMOOTHING = 1.0;
        solver = new ShotSolver(distance -> FLIGHT_S);
    }

    @Test
    public void standingStillAimsStraightAtTheCell() {
        ShotSolution shot = solver.update(0, 0, 0, 0, 0, 0, 0.01, 100, 0);
        assertEquals(0.0, shot.turretDeg, EPS);
        assertEquals(100 - OFFSET, shot.distanceIn, EPS);
        assertEquals(100.0, shot.aimX, EPS);
        assertEquals(0.0, shot.aimY, EPS);
    }

    @Test
    public void cellToTheLeftIsPositiveTurretAngle() {
        ShotSolution shot = solver.update(0, 0, 0, 0, 0, 0, 0.01, 0, 100);
        assertEquals(Math.toDegrees(Math.atan2(100, -OFFSET)), shot.turretDeg, EPS);
    }

    @Test
    public void constantVelocityLeadsByFlightTime() {
        solver.update(0, 0, 0, 0, 20, 0, 0.01, 100, 0);
        ShotSolution shot = solver.update(0, 0, 0, 0, 20, 0, 0.01, 100, 0);
        assertEquals(3.0, shot.releaseY, EPS);
        assertEquals(100.0, shot.aimX, EPS);
        assertEquals(-10.0, shot.aimY, EPS);
        assertEquals(20.0, shot.releaseSpeed, EPS);
        assertEquals(Math.toDegrees(Math.atan2(-13, 100 - OFFSET)), shot.turretDeg, EPS);
    }

    @Test
    public void brakingToAStopBeforeReleaseRemovesTheLead() {
        solver.update(0, 0, 0, 0, 40, 0, 0.1, 100, 0);
        ShotSolution shot = solver.update(0, 0, 0, 0, 20, 0, 0.1, 100, 0);
        assertEquals(0.0, shot.releaseSpeed, EPS);
        assertEquals(1.0, shot.releaseY, EPS);
        assertEquals(100.0, shot.aimX, EPS);
        assertEquals(0.0, shot.aimY, EPS);
    }

    @Test
    public void brakingSlowlyShrinksTheLeadButNeverFlipsIt() {
        solver.update(0, 0, 0, 0, 40, 0, 0.1, 100, 0);
        ShotSolution shot = solver.update(0, 0, 0, 0, 38, 0, 0.1, 100, 0);
        assertEquals(35.0, shot.releaseSpeed, EPS);
        assertEquals(5.475, shot.releaseY, EPS);
        assertEquals(-17.5, shot.aimY, EPS);
    }

    @Test
    public void belowMinimumSpeedThereIsNoLead() {
        ShotSolution shot = solver.update(0, 0, 0, 0, 2, 0, 0.01, 100, 0);
        assertEquals(0.0, shot.aimY, EPS);
        assertEquals(0.0, shot.releaseY, EPS);
    }

    @Test
    public void shootOnMoveOffIgnoresVelocity() {
        ShotSolver.SHOOT_ON_MOVE = false;
        ShotSolution shot = solver.update(0, 0, 0, 0, 20, 0, 0.01, 100, 0);
        assertEquals(0.0, shot.aimY, EPS);
        assertEquals(0.0, shot.releaseY, EPS);
        assertEquals(OFFSET, shot.releaseX, EPS);
    }

    @Test
    public void turningUsesTheHeadingAtRelease() {
        ShotSolution shot = solver.update(0, 0, 0, 0, 0, 1.0, 0.01, 100, 0);
        double heading = (1.0 - 0.35) * 0.15; // only the turn rate above MIN_OMEGA_RAD_S leads
        double rx = OFFSET * Math.cos(heading);
        double ry = OFFSET * Math.sin(heading);
        assertEquals(Math.toDegrees(Math.atan2(-ry, 100 - rx) - heading), shot.turretDeg, EPS);
    }

    @Test
    public void noisyVelocityIsSmoothedBeforeItLeads() {
        ShotSolver.VELOCITY_SMOOTHING = 0.25;
        ShotSolver.RELEASE_LATENCY_S = 0; // release speed = the smoothed speed, no acceleration term
        solver.update(0, 0, 0, 0, 20, 0, 0.02, 100, 0);
        ShotSolution jolt = solver.update(0, 0, 0, 0, 40, 0, 0.02, 100, 0);
        assertEquals("a one-loop jolt moves the lead a quarter of the way", 25.0, jolt.releaseSpeed, 1e-9);
    }

    @Test
    public void brakingIsFollowedFastOnceTwoLoopsInARowAreSlower() {
        ShotSolver.VELOCITY_SMOOTHING = 0.25;
        ShotSolver.BRAKE_VELOCITY_SMOOTHING = 0.8;
        ShotSolver.RELEASE_LATENCY_S = 0; // release speed = the smoothed speed
        solver.update(0, 0, 0, 0, 40, 0, 0.02, 100, 0);
        ShotSolution first = solver.update(0, 0, 0, 0, 20, 0, 0.02, 100, 0);
        assertEquals("one slow loop could be noise: normal smoothing", 35.0, first.releaseSpeed, 1e-9);
        assertEquals(false, first.braking);
        ShotSolution second = solver.update(0, 0, 0, 0, 20, 0, 0.02, 100, 0);
        assertEquals(true, second.braking);
        assertEquals("second slow loop: braking, follows fast", 23.0, second.releaseSpeed, 1e-9);
    }

    @Test
    public void theAimGoalMovesTheTurretButNotTheDistance() {
        ShotSolution atCell = solver.update(0, 0, 0, 0, 0, 0, 0.01, 100, 0, 100, 0);
        double distance = atCell.distanceIn;
        ShotSolution shot = solver.update(0, 0, 0, 0, 0, 0, 0.01, 100, 10, 100, 0);
        assertEquals(distance, shot.distanceIn, EPS);
        assertEquals(Math.toDegrees(Math.atan2(10, 100 - OFFSET)), shot.turretDeg, EPS);
        assertEquals(10.0, shot.aimY, EPS);
    }

    @Test
    public void aSolverWithShootOnMoveOffDoesNotLead() {
        solver.setShootOnMove(false);
        ShotSolution shot = solver.update(0, 0, 0, 0, 20, 0, 0.01, 100, 0);
        assertEquals(0.0, shot.aimY, EPS);
        assertEquals(0.0, shot.releaseY, EPS);
    }

    @Test
    public void speedingUpIsNotBraking() {
        ShotSolver.VELOCITY_SMOOTHING = 0.25;
        ShotSolver.BRAKE_VELOCITY_SMOOTHING = 0.8;
        ShotSolver.RELEASE_LATENCY_S = 0;
        solver.update(0, 0, 0, 0, 20, 0, 0.02, 100, 0);
        solver.update(0, 0, 0, 0, 40, 0, 0.02, 100, 0);
        ShotSolution shot = solver.update(0, 0, 0, 0, 40, 0, 0.02, 100, 0);
        assertEquals(false, shot.braking);
        assertEquals(25.0 + 0.25 * 15.0, shot.releaseSpeed, 1e-9);
    }

    @Test
    public void aSmallTurnRateFromShakingDoesNotMoveTheAim() {
        ShotSolution still = solver.update(0, 0, 0, 0, 0, 0, 0.01, 100, 0);
        double straight = still.turretDeg;
        ShotSolution shaken = solver.update(0, 0, 0, 0, 0, 0.3, 0.01, 100, 0);
        assertEquals(straight, shaken.turretDeg, EPS);
        shaken = solver.update(0, 0, 0, 0, 0, -0.3, 0.01, 100, 0);
        assertEquals(straight, shaken.turretDeg, EPS);
    }

    @Test
    public void turretRateFollowsAngleChange() {
        ShotSolution first = solver.update(0, 0, 0, 0, 0, 0, 0.1, 100, 0);
        double firstDeg = first.turretDeg;
        ShotSolution second = solver.update(0, 0, 0.1, 0, 0, 0, 0.1, 100, 0);
        assertEquals((second.turretDeg - firstDeg) / 0.1, second.turretRateDegPerS, EPS);
    }

    @Test
    public void nonFiniteVelocityResetsFiltersAndKeepsTheLastSolution() {
        solver.update(0, 0, 0, 0, 20, 0, 0.01, 100, 0);
        solver.update(0, 0, 0, 0, 20, 0, 0.01, 100, 0);
        ShotSolution shot = solver.update(0, 0, 0, Double.NaN, 20, 0, 0.01, 100, 0);
        assertEquals(-10.0, shot.aimY, EPS);
        assertEquals(0.0, shot.turretRateDegPerS, EPS);
        ShotSolution next = solver.update(0, 0, 0, 0, 20, 0, 0.01, 100, 0);
        assertEquals(-10.0, next.aimY, EPS);
        assertTrue(Double.isFinite(next.turretDeg));
        assertTrue(Double.isFinite(next.turretRateDegPerS));
    }

    @Test
    public void nonFinitePoseRecoversOnTheNextGoodLoop() {
        solver.update(0, 0, 0, 0, 0, 0, 0.01, 100, 0);
        solver.update(Double.NaN, 0, 0, 0, 0, 0, 0.01, 100, 0);
        ShotSolution next = solver.update(0, 0, 0.1, 0, 0, 0, 0.01, 100, 0);
        assertTrue(Double.isFinite(next.turretDeg));
        assertTrue(Double.isFinite(next.distanceIn));
        assertTrue(Double.isFinite(next.turretRateDegPerS));
    }

    @Test
    public void infinityIsTreatedLikeNaN() {
        solver.update(0, 0, 0, 0, 20, 0, 0.01, 100, 0);
        ShotSolution shot = solver.update(0, 0, 0, 0, Double.POSITIVE_INFINITY, 0, 0.01, 100, 0);
        assertEquals(0.0, shot.turretRateDegPerS, EPS);
        ShotSolution next = solver.update(0, 0, 0, 0, 20, 0, 0.01, 100, 0);
        assertTrue(Double.isFinite(next.aimY));
        assertTrue(Double.isFinite(next.turretRateDegPerS));
    }
}
