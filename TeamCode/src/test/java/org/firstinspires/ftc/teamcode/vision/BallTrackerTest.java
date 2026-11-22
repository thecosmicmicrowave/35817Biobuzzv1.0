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

    @Before
    public void setUp() {
        saved = new double[] {BallTracker.MATCH_IN, BallTracker.MAX_LOOK_TURN_DEG_S, BallTracker.MAX_LOOK_SPEED_IN_S};
        savedSeen = BallTracker.MIN_SEEN_FRAMES;
        savedHistory = PoseHistory.HISTORY_MS;
        // These scripted histories span up to 3 s.
        PoseHistory.HISTORY_MS = 5000;
        BallTracker.MATCH_IN = 2.5;
        BallTracker.MIN_SEEN_FRAMES = 2;
        BallTracker.MAX_LOOK_TURN_DEG_S = 90;
        BallTracker.MAX_LOOK_SPEED_IN_S = 40;
    }

    @After
    public void tearDown() {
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
}
