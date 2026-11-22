package org.firstinspires.ftc.teamcode.vision;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;

import org.junit.Test;

public class PoseHistoryTest {

    private static final long MS = 1_000_000L;
    private static final double EPS = 1e-9;

    private static double wrapDeg(double rad) {
        return Math.toDegrees(Math.atan2(Math.sin(rad), Math.cos(rad)));
    }

    @Test
    public void aPoseBetweenTwoRecordsIsInterpolated() {
        PoseHistory h = new PoseHistory();
        h.record(0, new Pose(0, 0, 0));
        h.record(100 * MS, new Pose(10, 20, Math.toRadians(90)));
        Pose p = h.poseAt(25 * MS);
        assertEquals(2.5, p.x(), EPS);
        assertEquals(5, p.y(), EPS);
        assertEquals(22.5, wrapDeg(p.heading()), 1e-6);
    }

    @Test
    public void theHeadingIsInterpolatedTheShortWayAcrossTheWrap() {
        PoseHistory h = new PoseHistory();
        h.record(0, new Pose(0, 0, Math.toRadians(170)));
        h.record(100 * MS, new Pose(0, 0, Math.toRadians(-170)));
        assertEquals(180, Math.abs(wrapDeg(h.poseAt(50 * MS).heading())), 1e-6);
        assertEquals(175, wrapDeg(h.poseAt(25 * MS).heading()), 1e-6);
    }

    @Test
    public void timesOutsideTheRecordsAreClampedToTheEnds() {
        PoseHistory h = new PoseHistory();
        assertNull(h.poseAt(0));
        h.record(100 * MS, new Pose(1, 2, 0.1));
        h.record(200 * MS, new Pose(3, 4, 0.2));
        assertEquals(1, h.poseAt(0).x(), EPS);
        assertEquals(3, h.poseAt(500 * MS).x(), EPS);
        assertEquals(0.2, h.poseAt(500 * MS).heading(), EPS);
        assertEquals(100 * MS, h.oldestNs());
        assertEquals(200 * MS, h.newestNs());
    }

    @Test
    public void onlyAboutTheLastSecondIsKept() {
        PoseHistory h = new PoseHistory();
        for (int i = 0; i <= 150; i++) {
            h.record(i * 20 * MS, new Pose(i, 0, 0));
        }
        long newest = 150 * 20 * MS;
        assertEquals(newest, h.newestNs());
        assertTrue("oldest " + h.oldestNs() / MS, h.oldestNs() >= newest - (long) (PoseHistory.HISTORY_MS * MS));
        assertTrue("oldest " + h.oldestNs() / MS, h.oldestNs() <= newest - (long) (PoseHistory.HISTORY_MS * MS)
                + 20 * MS);
        // A loop far faster than 50 Hz still keeps the buffer bounded and the newest record.
        PoseHistory fast = new PoseHistory();
        for (int i = 0; i < 5000; i++) {
            fast.record(i * MS / 2, new Pose(i, 0, 0));
        }
        assertEquals(4999, fast.poseAt(fast.newestNs()).x(), EPS);
        assertTrue(fast.size() <= PoseHistory.CAPACITY);
    }

    @Test
    public void aRecordOlderThanTheNewestIsIgnoredAndASameTimeRecordReplacesIt() {
        PoseHistory h = new PoseHistory();
        h.record(100 * MS, new Pose(1, 0, 0));
        h.record(50 * MS, new Pose(9, 0, 0));
        assertEquals(1, h.size());
        h.record(100 * MS, new Pose(2, 0, 0));
        assertEquals(1, h.size());
        assertEquals(2, h.poseAt(100 * MS).x(), EPS);
    }

    @Test
    public void turnRateAndSpeedComeFromTheRecordsAroundTheTime() {
        PoseHistory h = new PoseHistory();
        // 40 in/s along x while turning 90 deg/s, recorded every 20 ms.
        for (int i = 0; i <= 50; i++) {
            double t = i * 0.02;
            h.record(i * 20 * MS, new Pose(40 * t, 0, Math.toRadians(90 * t)));
        }
        assertEquals(90, h.turnRateDegS(500 * MS), 1e-6);
        assertEquals(40, h.speedInS(500 * MS), 1e-6);
        // At the ends the window is clamped: still the right rates.
        assertEquals(90, h.turnRateDegS(0), 1e-6);
        assertEquals(40, h.speedInS(1000 * MS), 1e-6);
        // Still: zero, and one record alone is zero.
        PoseHistory still = new PoseHistory();
        still.record(0, new Pose(5, 5, 1));
        assertEquals(0, still.turnRateDegS(0), EPS);
        assertEquals(0, still.speedInS(0), EPS);
    }
}
