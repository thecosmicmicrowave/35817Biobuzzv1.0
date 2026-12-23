package org.firstinspires.ftc.teamcode.vision;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

public class BallTrackerTest {

    private static final long MS = 1_000_000L;
    private double[] saved;
    private int savedSeen;
    private double savedHistory;

    private double savedRange;

    @Before
    public void setUp() {
        saved = new double[] {BallTracker.MATCH_IN, BallTracker.MAX_LOOK_TURN_DEG_S, BallTracker.MAX_LOOK_SPEED_IN_S};
        savedSeen = BallTracker.MIN_SEEN_FRAMES;
        savedHistory = PoseHistory.HISTORY_MS;
        // These scripted histories span up to 3 s.
        PoseHistory.HISTORY_MS = 5000;
        savedRange = BallGeometry.MAX_RANGE_IN;
        // These scenes were written with the camera seeing 72 in out.
        BallGeometry.MAX_RANGE_IN = 72;
        BallTracker.MATCH_IN = 2.5;
        BallTracker.MIN_SEEN_FRAMES = 2;
        BallTracker.MAX_LOOK_TURN_DEG_S = 90;
        BallTracker.MAX_LOOK_SPEED_IN_S = 40;
    }

    @After
    public void tearDown() {
        BallGeometry.MAX_RANGE_IN = savedRange;
        BallTracker.MATCH_IN = saved[0];
        BallTracker.MAX_LOOK_TURN_DEG_S = saved[1];
        BallTracker.MAX_LOOK_SPEED_IN_S = saved[2];
        BallTracker.MIN_SEEN_FRAMES = savedSeen;
        PoseHistory.HISTORY_MS = savedHistory;
    }

    /** The boxes {tx, ty, confidence} a camera at pose sees for these balls. */
    private static List<double[]> boxes(Pose pose, FloorBall... balls) {
        List<double[]> out = new ArrayList<>();
        for (FloorBall b : balls) {
            double[] a = BallGeometry.toAngles(b, pose);
            out.add(new double[] {a[0], a[1], 0.8});
        }
        return out;
    }

    /** A robot standing at (110, 30) turning from 60 to 120 deg at 30 deg/s, recorded every 20 ms for 2 s. */
    private static PoseHistory slowTurn() {
        PoseHistory h = new PoseHistory();
        for (int i = 0; i <= 100; i++) {
            h.record(i * 20 * MS, new Pose(110, 30, Math.toRadians(60 + 30 * i * 0.02)));
        }
        return h;
    }

    @Test
    public void theSameBallSeenFromDifferentPosesIsOneBallAtItsSpot() {
        PoseHistory h = slowTurn();
        BallTracker t = new BallTracker(h, 0);
        FloorBall ball = new FloorBall(112, 62);
        for (int i = 0; i < 6; i++) {
            long at = (1000 + i * 150) * MS;
            assertEquals(BallTracker.ACCEPTED, t.addFrame(at, boxes(h.poseAt(at), ball)));
        }
        assertEquals(1, t.balls().size());
        assertEquals(112, t.balls().get(0).x, 1e-6);
        assertEquals(62, t.balls().get(0).y, 1e-6);
        assertEquals(6, (int) t.tracks().get(0)[2]);
        assertEquals(0.8, t.tracks().get(0)[3], 1e-9);
    }

    @Test
    public void twoBallsThreeInchesApartStayTwoFromAnyPose() {
        PoseHistory h = slowTurn();
        BallTracker t = new BallTracker(h, 0);
        FloorBall a = new FloorBall(110, 60);
        FloorBall b = new FloorBall(113, 60);
        for (int i = 0; i < 5; i++) {
            long at = (500 + i * 200) * MS;
            t.addFrame(at, boxes(h.poseAt(at), a, b));
        }
        assertEquals(2, t.balls().size());
        // ...also when each frame shows only one of them, alternately (no frame keeps them apart).
        BallTracker alt = new BallTracker(h, 0);
        for (int i = 0; i < 6; i++) {
            long at = (500 + i * 200) * MS;
            alt.addFrame(at, boxes(h.poseAt(at), i % 2 == 0 ? a : b));
        }
        assertEquals(2, alt.balls().size());
    }

    @Test
    public void aBallInOnlyOneFrameIsDroppedAndTooFewFramesSeeNothing() {
        PoseHistory h = slowTurn();
        BallTracker t = new BallTracker(h, 0);
        FloorBall ball = new FloorBall(112, 62);
        FloorBall flicker = new FloorBall(100, 55);
        t.addFrame(100 * MS, boxes(h.poseAt(100 * MS), ball, flicker));
        t.addFrame(200 * MS, boxes(h.poseAt(200 * MS), ball));
        // Two frames: under MIN_FRAMES, nothing yet.
        assertTrue(t.balls().isEmpty());
        t.addFrame(300 * MS, boxes(h.poseAt(300 * MS), ball));
        assertEquals(1, t.balls().size());
        assertEquals(112, t.balls().get(0).x, 1e-6);
    }

    @Test
    public void framesWhileTurningOrDrivingFastAreDroppedAsBlurred() {
        PoseHistory h = new PoseHistory();
        // 0-1 s: turning at 120 deg/s in place; 1-2 s: driving at 50 in/s; 2-3 s: driving at 30 in/s.
        double heading = 0;
        double y = 0;
        for (int i = 0; i <= 150; i++) {
            double t = i * 0.02;
            if (t <= 1) {
                heading = Math.toRadians(120 * t);
            } else if (t <= 2) {
                y = 50 * (t - 1);
            } else {
                y = 50 + 30 * (t - 2);
            }
            h.record(i * 20 * MS, new Pose(110, 30 + y, heading));
        }
        BallTracker t = new BallTracker(h, 0);
        List<double[]> none = Collections.emptyList();
        assertEquals(BallTracker.BLURRED, t.addFrame(500 * MS, none));
        assertEquals(BallTracker.BLURRED, t.addFrame(1500 * MS, none));
        assertEquals(BallTracker.ACCEPTED, t.addFrame(2500 * MS, none));
        assertEquals(2, t.blurred());
        assertEquals(1, t.frames());
    }

    @Test
    public void aFrameCapturedBeforeTheWatchBeganOrTheHistoryIsTooOld() {
        PoseHistory h = slowTurn();
        BallTracker t = new BallTracker(h, 500 * MS);
        List<double[]> none = Collections.emptyList();
        assertEquals(BallTracker.TOO_OLD, t.addFrame(400 * MS, none));
        assertEquals(BallTracker.ACCEPTED, t.addFrame(495 * MS, none));
        assertEquals(1, t.tooOld());
        BallTracker empty = new BallTracker(new PoseHistory(), 0);
        assertEquals(BallTracker.TOO_OLD, empty.addFrame(10 * MS, none));
    }

    @Test
    public void placedBallsFuseTheSameWay() {
        PoseHistory h = slowTurn();
        BallTracker t = new BallTracker(h, 0);
        for (int i = 0; i < 3; i++) {
            List<FloorBall> seen = new ArrayList<>();
            seen.add(new FloorBall(120 + 0.2 * i, 40));
            t.addPlaced((100 + 100 * i) * MS, seen);
        }
        assertEquals(1, t.balls().size());
        assertEquals(120.2, t.balls().get(0).x, 1e-9);
    }

    /** A still robot at (110, 30) facing up the field, recorded for 3 s. */
    private static PoseHistory still() {
        PoseHistory h = new PoseHistory();
        for (int i = 0; i <= 150; i++) {
            h.record(i * 20 * MS, new Pose(110, 30, Math.PI / 2));
        }
        return h;
    }

    /** The box {tx, ty, conf} for ball b from pose, ty moved by dty degrees (detector jitter). */
    private static double[] box(Pose pose, FloorBall b, double dtx, double dty) {
        double[] a = BallGeometry.toAngles(b, pose);
        return new double[] {a[0] + dtx, a[1] + dty, 0.8};
    }

    private static double nearest(List<FloorBall> balls, FloorBall b) {
        double best = Double.MAX_VALUE;
        for (FloorBall c : balls) {
            best = Math.min(best, Math.hypot(c.x - b.x, c.y - b.y));
        }
        return best;
    }

    @Test
    public void twoFarBallsThreeInchesApartSeenTogetherWithJitterStayTwo() {
        // 55 and 58 in up the field from the lens, one behind the other (the along-sight tolerance there is ~16 in,
        // far over the 3 in between them), and side by side 3 in apart at 55 in.
        PoseHistory h = still();
        Pose pose = h.poseAt(0);
        double lensY = 30 + BallGeometry.CAM_FORWARD_IN;
        FloorBall[][] pairs = {{new FloorBall(110, lensY + 55), new FloorBall(110, lensY + 58)},
                {new FloorBall(108.5, lensY + 55), new FloorBall(111.5, lensY + 55)}};
        double[] jitter = {0.25, -0.3, 0.1, -0.15, 0.3, -0.2, 0.05, -0.25, 0.2, -0.1};
        for (FloorBall[] pair : pairs) {
            BallTracker t = new BallTracker(h, 0);
            for (int i = 0; i < jitter.length; i++) {
                List<double[]> frame = new ArrayList<>();
                frame.add(box(pose, pair[0], 0.05 * jitter[i], jitter[i]));
                frame.add(box(pose, pair[1], -0.05 * jitter[(i + 3) % 10], jitter[(i + 3) % 10]));
                t.addFrame((100 + 60 * i) * MS, frame);
            }
            assertEquals("balls for the pair at " + pair[0].x + ", " + pair[0].y, 2, t.balls().size());
        }
    }

    @Test
    public void oneFarBallJitteringIsOneBall() {
        PoseHistory h = still();
        Pose pose = h.poseAt(0);
        FloorBall far = new FloorBall(111, 30 + BallGeometry.CAM_FORWARD_IN + 58);
        double[] jitter = {0.3, -0.3, 0.25, -0.2, 0.1, -0.35, 0.2, -0.05, 0.3, -0.3};
        BallTracker t = new BallTracker(h, 0);
        for (int i = 0; i < jitter.length; i++) {
            t.addFrame((100 + 60 * i) * MS, java.util.Collections.singletonList(box(pose, far, 0.1 * jitter[i],
                    jitter[i])));
        }
        assertEquals(1, t.balls().size());
        assertTrue(nearest(t.balls(), far) < 1.5);
    }

    @Test
    public void aTrackBuiltFromAMergedBoxSplitsWhenTwoBallsShowInOneFrame() {
        // Side by side 3 in apart at 40 in. The first 3 frames show one box between them (the detector merged
        // them); then 6 frames show both. The tracks must end at the two balls, not dragged toward the merged box.
        PoseHistory h = still();
        Pose pose = h.poseAt(0);
        double y = 30 + BallGeometry.CAM_FORWARD_IN + 40;
        FloorBall left = new FloorBall(108.5, y);
        FloorBall right = new FloorBall(111.5, y);
        FloorBall mid = new FloorBall(110, y);
        BallTracker t = new BallTracker(h, 0);
        int f = 0;
        for (int i = 0; i < 3; i++) {
            t.addFrame((100 + 60 * f++) * MS, java.util.Collections.singletonList(box(pose, mid, 0, 0)));
        }
        for (int i = 0; i < 6; i++) {
            List<double[]> frame = new ArrayList<>();
            frame.add(box(pose, left, 0, 0));
            frame.add(box(pose, right, 0, 0));
            t.addFrame((100 + 60 * f++) * MS, frame);
        }
        assertEquals(2, t.balls().size());
        assertTrue("left ball off by " + nearest(t.balls(), left), nearest(t.balls(), left) < 0.3);
        assertTrue("right ball off by " + nearest(t.balls(), right), nearest(t.balls(), right) < 0.3);
    }

    /** Fix 8: a box {tx, ty, confidence, rw, rh} for the ball seen from pose. */
    private static double[] sized(Pose pose, FloorBall ball, double rw, double rh) {
        double[] a = BallGeometry.toAngles(ball, pose);
        return new double[] {a[0], a[1], 0.8, rw, rh};
    }

    @Test
    public void eachTrackKeepsTheMeanBoxRatiosOfItsDetections() {
        PoseHistory h = still();
        Pose pose = h.poseAt(0);
        FloorBall ball = new FloorBall(110, 70);
        BallTracker t = new BallTracker(h, 0);
        double[] rw = {1.0, 1.2, 1.1, Double.NaN};
        for (int i = 0; i < 4; i++) {
            t.addFrame((100 + 60 * i) * MS, Collections.singletonList(sized(pose, ball, rw[i], 0.9)));
        }
        double[] track = t.tracks().get(0);
        assertEquals(4, (int) track[2]);
        assertEquals("NaN ratios are left out", 1.1, track[4], 1e-9);
        assertEquals(0.9, track[5], 1e-9);
        // Boxes with no size (old 3-value boxes) give unknown ratios.
        BallTracker u = new BallTracker(h, 0);
        for (int i = 0; i < 4; i++) {
            u.addFrame((100 + 60 * i) * MS, boxes(pose, ball));
        }
        assertTrue(Double.isNaN(u.tracks().get(0)[4]));
        assertTrue(Double.isNaN(u.tracks().get(0)[5]));
    }

    @Test
    public void aRestartedMergedTrackDropsTheMergedBoxRatios() {
        PoseHistory h = still();
        Pose pose = h.poseAt(0);
        double y = 30 + BallGeometry.CAM_FORWARD_IN + 40;
        FloorBall left = new FloorBall(108.5, y);
        FloorBall right = new FloorBall(111.5, y);
        FloorBall mid = new FloorBall(110, y);
        BallTracker t = new BallTracker(h, 0);
        int f = 0;
        for (int i = 0; i < 3; i++) {
            t.addFrame((100 + 60 * f++) * MS, Collections.singletonList(sized(pose, mid, 1.3, 1.3)));
        }
        for (int i = 0; i < 4; i++) {
            List<double[]> frame = new ArrayList<>();
            frame.add(sized(pose, left, 1.0, 1.0));
            frame.add(sized(pose, right, 1.0, 1.0));
            t.addFrame((100 + 60 * f++) * MS, frame);
        }
        assertEquals(2, t.tracks().size());
        for (double[] track : t.tracks()) {
            assertEquals(1.0, track[4], 1e-9);
            assertEquals(1.0, track[5], 1e-9);
        }
    }
}
