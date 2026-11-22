package org.firstinspires.ftc.teamcode.vision;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

public class DetectionFuserTest {

    private static final double EPS = 1e-9;

    private static double[] d(double tx, double ty) {
        return new double[] {tx, ty};
    }

    private static List<double[]> frame(double[]... dets) {
        return new ArrayList<>(Arrays.asList(dets));
    }

    @Test
    public void oneBallJitteringAcrossFramesIsOneBallAtTheMeanAngle() {
        List<List<double[]>> frames = Arrays.asList(
                frame(d(5.0, -4.0)), frame(d(5.8, -4.6)), frame(d(4.4, -3.5)),
                frame(d(5.2, -4.4)), frame(d(4.6, -3.5)));
        List<double[]> balls = DetectionFuser.fuse(frames, 2.0, 3);
        assertEquals(1, balls.size());
        assertEquals(5.0, balls.get(0)[0], EPS);
        assertEquals(-4.0, balls.get(0)[1], EPS);
    }

    @Test
    public void fourBallsOverFiveFramesAreFourBalls() {
        List<List<double[]>> frames = new ArrayList<>();
        for (int i = 0; i < 5; i++) {
            double j = (i % 2 == 0 ? 0.6 : -0.6);
            frames.add(frame(d(-15 + j, -2 - j), d(-3 - j, -8 + j), d(4 + j, -1), d(12, -6 + j)));
        }
        assertEquals(4, DetectionFuser.fuse(frames, 2.0, 3).size());
    }

    @Test
    public void aDetectionSeenInOnlyOneFrameIsDropped() {
        List<List<double[]>> frames = Arrays.asList(
                frame(d(0, -5)), frame(d(0, -5), d(20, 3)), frame(d(0, -5)), frame(d(0, -5)), frame(d(0, -5)));
        List<double[]> balls = DetectionFuser.fuse(frames, 2.0, 3);
        assertEquals(1, balls.size());
        assertEquals(0, balls.get(0)[0], EPS);
    }

    @Test
    public void twoBallsCloseTogetherInOneFrameStayTwo() {
        List<List<double[]>> frames = new ArrayList<>();
        for (int i = 0; i < 5; i++) {
            frames.add(frame(d(0, -5), d(1.5, -5)));
        }
        assertEquals(2, DetectionFuser.fuse(frames, 2.0, 3).size());
    }

    @Test
    public void eachTrackTakesTheNearestDetectionNotTheFirst() {
        // Frame 2 lists the far detection first: it must still join the track it is nearest to.
        List<List<double[]>> frames = Arrays.asList(
                frame(d(0, 0), d(3, 0)), frame(d(3.2, 0), d(0.2, 0)), frame(d(0.1, 0), d(2.9, 0)));
        List<double[]> balls = DetectionFuser.fuse(frames, 2.0, 3);
        assertEquals(2, balls.size());
        double a = Math.min(balls.get(0)[0], balls.get(1)[0]);
        double b = Math.max(balls.get(0)[0], balls.get(1)[0]);
        assertEquals(0.1, a, EPS);
        assertEquals(3.0333333333333337, b, 1e-9);
    }

    @Test
    public void minHitsBelowOneCountsAsOneAndNoFramesIsNoBalls() {
        assertEquals(1, DetectionFuser.fuse(Collections.singletonList(frame(d(1, 1))), 2.0, 0).size());
        assertTrue(DetectionFuser.fuse(Collections.<List<double[]>>emptyList(), 2.0, 3).isEmpty());
    }

    @Test
    public void minHitsForFiveFramesAtSixtyPercentIsThree() {
        assertEquals(3, DetectionFuser.minHits(5, 0.6));
        assertEquals(1, DetectionFuser.minHits(1, 0.6));
        assertEquals(1, DetectionFuser.minHits(0, 0.6));
    }

    @Test
    public void aBallMissingFromTwoOfFiveFramesIsKeptAndEachBallCarriesItsHitCount() {
        // Ball A in every frame; ball B missed in frames 2 and 4 (3 of 5 = the 60% needed).
        List<List<double[]>> frames = Arrays.asList(
                frame(d(-8, -5), d(6, -3)), frame(d(-8.2, -5.1)), frame(d(-7.9, -4.9), d(6.2, -3.1)),
                frame(d(-8.1, -5)), frame(d(-8, -5.2), d(5.8, -2.9)));
        List<double[]> balls = DetectionFuser.fuse(frames, 2.0, DetectionFuser.minHits(5, 0.6));
        assertEquals(2, balls.size());
        double[] a = balls.get(0)[0] < 0 ? balls.get(0) : balls.get(1);
        double[] b = balls.get(0)[0] < 0 ? balls.get(1) : balls.get(0);
        // {tx, ty, hits, confidence, box rw, box rh} (Fix 8 added the box ratios; NaN here, no sizes given).
        assertEquals(6, b.length);
        assertTrue(Double.isNaN(b[4]) && Double.isNaN(b[5]));
        assertEquals(5, a[2], EPS);
        assertEquals(3, b[2], EPS);
        assertEquals(6.0, b[0], 1e-9);
    }

    @Test
    public void eachBallCarriesItsMeanConfidence() {
        List<List<double[]>> frames = Arrays.asList(
                frame(new double[] {1, 1, 0.4}), frame(new double[] {1.1, 1, 0.6}), frame(new double[] {0.9, 1, 0.5}));
        List<double[]> balls = DetectionFuser.fuse(frames, 2.0, 2);
        assertEquals(1, balls.size());
        assertEquals(0.5, balls.get(0)[3], 1e-9);
    }

    @Test
    public void theDefaultsKeepAFarBallSeenInTwoOfFiveFrames() {
        assertEquals(0.35, LimelightBallFinder.MIN_CONFIDENCE, 1e-9);
        assertEquals(2, DetectionFuser.minHits(5, LimelightBallFinder.MIN_SEEN_FRACTION));
        List<List<double[]>> frames = Arrays.asList(frame(d(3, -1)), frame(), frame(d(3.2, -1.1)), frame(),
                frame());
        assertEquals(1, LimelightBallFinder.fuseFrames(frames).size());
    }

    @Test
    public void onlyFramesCapturedAfterTheLookBeganAreUsed() {
        // fresh(hub staleness, capture age, ms into the look)
        // A result captured 5 ms ago at the start of the look: within the 10 ms slack - fine.
        assertTrue(LimelightBallFinder.fresh(2, 5, 0));
        // Captured 50 ms ago only 10 ms into the look: taken before the look began (maybe still turning).
        assertTrue(!LimelightBallFinder.fresh(5, 50, 10));
        // Captured 50 ms ago, 60 ms in: captured during the look.
        assertTrue(LimelightBallFinder.fresh(5, 50, 60));
        // A result that sat on the hub longer than MAX_STALENESS_MS is skipped.
        assertTrue(!LimelightBallFinder.fresh(150, 150, 400));
    }

    @Test
    public void aSlowNeuralFrameCapturedDuringTheLookIsUsed() {
        // Neural detector: ~120 ms from capture to the hub, 5 ms on the hub. Captured 30 ms after the look began.
        assertTrue(LimelightBallFinder.fresh(5, 125, 155));
    }

    @Test
    public void aLookWithFewerThanMinFramesFramesGivesNoBalls() {
        int saved = LimelightBallFinder.MIN_FRAMES;
        try {
            LimelightBallFinder.MIN_FRAMES = 3;
            List<List<double[]>> two = Arrays.asList(frame(d(1, 1)), frame(d(1.1, 1)));
            assertTrue(LimelightBallFinder.fuseFrames(two).isEmpty());
            List<List<double[]>> three = Arrays.asList(frame(d(1, 1)), frame(d(1.1, 1)), frame(d(0.9, 1)));
            assertEquals(1, LimelightBallFinder.fuseFrames(three).size());
        } finally {
            LimelightBallFinder.MIN_FRAMES = saved;
        }
    }
}
