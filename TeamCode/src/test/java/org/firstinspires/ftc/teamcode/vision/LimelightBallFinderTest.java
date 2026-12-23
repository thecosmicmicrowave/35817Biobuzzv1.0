package org.firstinspires.ftc.teamcode.vision;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

public class LimelightBallFinderTest {

    private int savedFrames;
    private double savedTimeout;

    private double savedRange;

    @Before
    public void setUp() {
        savedFrames = LimelightBallFinder.FRAMES;
        savedTimeout = LimelightBallFinder.LOOK_TIMEOUT_MS;
        LimelightBallFinder.FRAMES = 5;
        LimelightBallFinder.LOOK_TIMEOUT_MS = 600;
        savedRange = BallGeometry.MAX_RANGE_IN;
        // These scenes were written with the camera seeing 72 in out.
        BallGeometry.MAX_RANGE_IN = 72;
    }

    @After
    public void tearDown() {
        BallGeometry.MAX_RANGE_IN = savedRange;
        LimelightBallFinder.FRAMES = savedFrames;
        LimelightBallFinder.LOOK_TIMEOUT_MS = savedTimeout;
    }

    /** A camera that plays a fixed list of results, one per read, the clock moving STEP_MS per read. */
    private static final class Script implements LimelightBallFinder.Source {
        static final long STEP_NS = 30_000_000L;
        final List<LimelightBallFinder.Frame> frames;
        final long[] clock = {0};
        int reads;
        int switches;

        Script(List<LimelightBallFinder.Frame> frames) {
            this.frames = frames;
        }

        @Override
        public LimelightBallFinder.Frame latest() {
            LimelightBallFinder.Frame f = frames.isEmpty() ? null : frames.get(Math.min(reads, frames.size() - 1));
            reads++;
            clock[0] += STEP_NS;
            return f;
        }

        @Override
        public void switchPipeline(int pipeline) {
            switches++;
        }

        @Override
        public void stop() {
        }

        @Override
        public boolean connected() {
            return true;
        }
    }

    private static LimelightBallFinder.Frame frame(double stamp, double staleness, double latency, int pipeline,
                                                   LimelightBallFinder.Detection... dets) {
        return new LimelightBallFinder.Frame(stamp, staleness, latency, pipeline, true, Arrays.asList(dets));
    }

    private static LimelightBallFinder.Detection ball(double tx, double ty, double conf) {
        return new LimelightBallFinder.Detection(LimelightBallFinder.BALL_CLASS, tx, ty, conf);
    }

    /**
     * Before the look (capture age 200 ms at 30 ms in), the same result again, stale on the hub, the wrong pipeline,
     * then five fresh frames with one ball (plus a low-confidence box and another class).
     */
    private static List<LimelightBallFinder.Frame> script() {
        List<LimelightBallFinder.Frame> f = new ArrayList<>();
        f.add(frame(1, 0, 200, LimelightBallFinder.PIPELINE, ball(2, -8, 0.9)));
        f.add(frame(1, 0, 200, LimelightBallFinder.PIPELINE, ball(2, -8, 0.9)));
        f.add(frame(2, 150, 0, LimelightBallFinder.PIPELINE, ball(2, -8, 0.9)));
        f.add(frame(3, 0, 10, LimelightBallFinder.PIPELINE + 1, ball(2, -8, 0.9)));
        for (int i = 0; i < 5; i++) {
            f.add(frame(10 + i, 5, 20, LimelightBallFinder.PIPELINE, ball(2 + 0.1 * i, -8, 0.8), ball(-10, -9, 0.2),
                    new LimelightBallFinder.Detection("red_nectar", 5, -9, 0.9)));
        }
        return f;
    }

    private static final Pose POSE = new Pose(110, 30, Math.PI / 2);

    @Test
    public void theIncrementalLookTakesTheSameFramesAsTheBlockingOne() {
        Script a = new Script(script());
        LimelightBallFinder blocking = new LimelightBallFinder(a, () -> a.clock[0]);
        List<FloorBall> slow = blocking.look(POSE);

        Script b = new Script(script());
        LimelightBallFinder incremental = new LimelightBallFinder(b, () -> b.clock[0]);
        BallFinder.Look look = incremental.startLook(POSE);
        List<FloorBall> fast = null;
        int polls = 0;
        while (fast == null) {
            fast = look.poll();
            polls++;
        }
        assertEquals(1, fast.size());
        assertEquals(slow.size(), fast.size());
        assertEquals(slow.get(0).x, fast.get(0).x, 1e-12);
        assertEquals(slow.get(0).y, fast.get(0).y, 1e-12);
        assertEquals(blocking.lastDetections(), incremental.lastDetections());
        assertTrue(incremental.lastDetections().get(0), incremental.lastDetections().get(0)
                .startsWith("5 frames, 5 boxes -> 1 balls"));
        assertTrue(incremental.lastDetections().toString(), incremental.lastDetections().get(2)
                .startsWith("skipped: 1 from before the look, 1 stale on hub, 1 wrong pipeline"));
        assertEquals(1, b.switches);
        // One read a poll, and done on the poll that took the fifth frame.
        assertEquals(polls, b.reads);
        assertEquals(9, polls);
        assertEquals(a.reads, b.reads);
    }

    @Test
    public void aPollReadsTheCameraAtMostOnceAndNeverSleeps() {
        Script idle = new Script(Collections.<LimelightBallFinder.Frame>emptyList());
        LimelightBallFinder finder = new LimelightBallFinder(idle, System::nanoTime);
        BallFinder.Look look = finder.startLook(POSE);
        assertEquals("starting a look reads nothing", 0, idle.reads);
        long t0 = System.nanoTime();
        for (int i = 0; i < 200; i++) {
            assertNull(look.poll());
            assertEquals(i + 1, idle.reads);
        }
        long ms = (System.nanoTime() - t0) / 1_000_000;
        // A 5 ms sleep per idle read would be a full second.
        assertTrue("200 polls took " + ms + " ms", ms < 100);
    }

    @Test
    public void aLookEndsByElapsedTimeWithoutEnoughFrames() {
        final long[] clock = {0};
        LimelightBallFinder.Source never = new LimelightBallFinder.Source() {
            @Override
            public LimelightBallFinder.Frame latest() {
                clock[0] += 50_000_000L;
                return null;
            }

            @Override
            public void switchPipeline(int pipeline) {
            }

            @Override
            public void stop() {
            }

            @Override
            public boolean connected() {
                return true;
            }
        };
        LimelightBallFinder finder = new LimelightBallFinder(never, () -> clock[0]);
        BallFinder.Look look = finder.startLook(POSE);
        int polls = 0;
        List<FloorBall> balls = null;
        while (balls == null && polls < 100) {
            balls = look.poll();
            polls++;
        }
        assertNotNull(balls);
        assertTrue(balls.isEmpty());
        // 600 ms at 50 ms a read: 12 reads, then the poll that sees the deadline.
        assertEquals(13, polls);
        assertTrue(finder.lastDetections().get(0).contains("too few frames"));
        // Done stays done: the same list, no more reads.
        assertTrue(look.poll() == balls);
    }

    /**
     * A camera in real time like the robot's: a new result every 60 ms (~16 fps), each captured 113 ms before it
     * reaches the hub, with two balls ahead.
     */
    private static final class LiveCamera implements LimelightBallFinder.Source {
        final long t0 = System.nanoTime();

        @Override
        public LimelightBallFinder.Frame latest() {
            double ms = (System.nanoTime() - t0) / 1e6;
            long n = (long) Math.floor(ms / 60);
            double staleness = ms - n * 60;
            return frame(n, staleness, 113, LimelightBallFinder.PIPELINE, ball(2, -8, 0.8), ball(-6, -10, 0.7));
        }

        @Override
        public void switchPipeline(int pipeline) {
        }

        @Override
        public void stop() {
        }

        @Override
        public boolean connected() {
            return true;
        }
    }

    @Test
    public void aLookSpreadOverLoopsKeepsEveryLoopShort() throws InterruptedException {
        // Before: the whole look in one loop.
        LimelightBallFinder blocking = new LimelightBallFinder(new LiveCamera(), System::nanoTime);
        long t0 = System.nanoTime();
        List<FloorBall> before = blocking.look(POSE);
        long t1 = System.nanoTime();
        BallPicker.plan(POSE, before, org.firstinspires.ftc.teamcode.field.Alliance.BLUE, 4).samples();
        long blockingLoopNs = System.nanoTime() - t0;
        long blockingPlanNs = System.nanoTime() - t1;

        // After: one poll per 20 ms loop; the loop that finishes the look also plans.
        LimelightBallFinder incremental = new LimelightBallFinder(new LiveCamera(), System::nanoTime);
        BallFinder.Look look = incremental.startLook(POSE);
        long worstPollNs = 0;
        long planLoopNs = 0;
        int loops = 0;
        List<FloorBall> after = null;
        while (after == null) {
            Thread.sleep(20);
            loops++;
            long a = System.nanoTime();
            after = look.poll();
            long b = System.nanoTime();
            if (after == null) {
                worstPollNs = Math.max(worstPollNs, b - a);
            } else {
                BallPicker.plan(POSE, after, org.firstinspires.ftc.teamcode.field.Alliance.BLUE, 4).samples();
                planLoopNs = System.nanoTime() - a;
            }
        }
        System.out.printf(java.util.Locale.US, "LimelightBallFinder: blocking look + plan in one loop %.1f ms"
                + " (plan %.2f ms); spread over %d loops: worst poll %.3f ms, finishing loop (poll + plan) %.2f ms%n",
                blockingLoopNs / 1e6, blockingPlanNs / 1e6, loops, worstPollNs / 1e6, planLoopNs / 1e6);
        assertEquals(before.size(), after.size());
        assertTrue(blockingLoopNs > 200e6);
        assertTrue("worst poll " + worstPollNs / 1e6 + " ms", worstPollNs < 20e6);
    }

    /** A history of a robot standing still at pose, 0-2 s. */
    private static PoseHistory still(Pose pose) {
        PoseHistory h = new PoseHistory();
        h.record(0, pose);
        h.record(2_000_000_000L, pose);
        return h;
    }

    /** Polls the watch reads times (one camera read each). */
    private static void pollTimes(BallFinder.Watch watch, int reads) {
        for (int i = 0; i < reads; i++) {
            watch.poll();
        }
    }

    @Test
    public void standingStillTheWatchTakesTheSameFramesAndBallsAsTheLook() {
        Script a = new Script(script());
        LimelightBallFinder looker = new LimelightBallFinder(a, () -> a.clock[0]);
        List<FloorBall> look = looker.look(POSE);

        Script b = new Script(script());
        LimelightBallFinder watcher = new LimelightBallFinder(b, () -> b.clock[0]);
        BallFinder.Watch watch = watcher.watch(still(POSE));
        pollTimes(watch, a.reads);
        assertEquals(5, watch.frames());
        assertEquals(look.size(), watch.balls().size());
        assertEquals(look.get(0).x, watch.balls().get(0).x, 0.05);
        assertEquals(look.get(0).y, watch.balls().get(0).y, 0.05);
        assertTrue(watch.lines().toString(), watch.lines().get(0).startsWith("5 frames, 5 boxes -> 1 balls"));
        assertTrue(watch.lines().toString(), watch.lines().get(1)
                .startsWith("skipped: 1 from before the look, 1 stale on hub, 1 wrong pipeline, 0 blurred"));
        assertEquals(1, b.switches);
    }

    @Test
    public void standingStillAFarBallWithJitteryAnglesIsStillOneBallWhereTheLookPutsIt() {
        // 60 in ahead of the lens, ty jittering +-0.3 deg (several inches of range at that distance).
        double[] far = BallGeometry.toAngles(new FloorBall(POSE.x(), POSE.y() + BallGeometry.CAM_FORWARD_IN + 60),
                POSE);
        double[] near = BallGeometry.toAngles(new FloorBall(POSE.x() - 4, POSE.y() + 30), POSE);
        List<LimelightBallFinder.Frame> f = new ArrayList<>();
        double[] jitter = {0.3, -0.3, 0.2, -0.25, 0.05};
        for (int i = 0; i < 5; i++) {
            f.add(frame(10 + i, 5, 20, LimelightBallFinder.PIPELINE, ball(far[0] + 0.05 * i, far[1] + jitter[i], 0.5),
                    ball(near[0], near[1] + jitter[i] / 3, 0.9)));
        }
        Script a = new Script(f);
        List<FloorBall> look = new LimelightBallFinder(a, () -> a.clock[0]).look(POSE);
        Script b = new Script(f);
        BallFinder.Watch watch = new LimelightBallFinder(b, () -> b.clock[0]).watch(still(POSE));
        pollTimes(watch, a.reads);
        assertEquals(2, look.size());
        assertEquals(2, watch.balls().size());
        for (int i = 0; i < 2; i++) {
            double best = Double.MAX_VALUE;
            for (FloorBall w : watch.balls()) {
                best = Math.min(best, Math.hypot(w.x - look.get(i).x, w.y - look.get(i).y));
            }
            assertTrue("ball " + i + " is " + best + " in from where the look put it", best < 0.3);
        }
    }

    /**
     * A robot at (110, 30) turning at 60 deg/s from 60 deg (t = 0) recorded every 20 ms; a camera reading a new
     * result each 30 ms read, each captured 118 ms (5 on the hub + 113 latency) before the read, showing the ball at
     * (112, 62) as it was at capture.
     */
    private static final class TurningCamera implements LimelightBallFinder.Source {
        static final FloorBall BALL = new FloorBall(112, 62);
        final PoseHistory truth;
        final long[] clock = {300_000_000L};
        int reads;

        TurningCamera(PoseHistory truth) {
            this.truth = truth;
        }

        @Override
        public LimelightBallFinder.Frame latest() {
            clock[0] += 30_000_000L;
            reads++;
            double[] a = BallGeometry.toAngles(BALL, truth.poseAt(clock[0] - 118_000_000L));
            return frame(reads, 5, 113, LimelightBallFinder.PIPELINE, ball(a[0], a[1], 0.9));
        }

        @Override
        public void switchPipeline(int pipeline) {
        }

        @Override
        public void stop() {
        }

        @Override
        public boolean connected() {
            return true;
        }
    }

    private static PoseHistory turning() {
        PoseHistory h = new PoseHistory();
        for (int i = 0; i <= 50; i++) {
            h.record(i * 20_000_000L, new Pose(110, 30, Math.toRadians(60 + 60 * i * 0.02)));
        }
        return h;
    }

    @Test
    public void aFrameTakenMidTurnIsPlacedWithThePoseAtItsCaptureTime() {
        PoseHistory h = turning();
        TurningCamera cam = new TurningCamera(h);
        LimelightBallFinder finder = new LimelightBallFinder(cam, () -> cam.clock[0]);
        BallFinder.Watch watch = finder.watch(h);
        pollTimes(watch, 12);
        assertTrue("frames " + watch.frames(), watch.frames() >= 5);
        assertEquals(1, watch.balls().size());
        FloorBall seen = watch.balls().get(0);
        double off = Math.hypot(seen.x - TurningCamera.BALL.x, seen.y - TurningCamera.BALL.y);
        assertTrue("placed " + off + " in from the ball", off < 1);
        // The old rule (the pose when the frame was read) puts the same frame several inches off.
        long readAt = 300_000_000L + 6 * 30_000_000L;
        double[] a = BallGeometry.toAngles(TurningCamera.BALL, h.poseAt(readAt - 118_000_000L));
        FloorBall old = BallGeometry.toField(a[0], a[1], h.poseAt(readAt));
        assertTrue("the old rule is only " + Math.hypot(old.x - 112, old.y - 62) + " in off",
                Math.hypot(old.x - 112, old.y - 62) > 2);
    }

    @Test
    public void framesWhileTurningTooFastCountAsBlurred() {
        PoseHistory h = new PoseHistory();
        for (int i = 0; i <= 50; i++) {
            h.record(i * 20_000_000L, new Pose(110, 30, Math.toRadians(60 + 150 * i * 0.02)));
        }
        TurningCamera cam = new TurningCamera(h);
        BallFinder.Watch watch = new LimelightBallFinder(cam, () -> cam.clock[0]).watch(h);
        pollTimes(watch, 12);
        assertEquals(0, watch.frames());
        assertTrue(watch.balls().isEmpty());
        assertTrue(watch.lines().toString(), watch.lines().get(1).contains("blurred")
                && !watch.lines().get(1).contains(" 0 blurred"));
    }

    @Test
    public void aWatchLoopStaysShort() throws InterruptedException {
        // One loop of the pickup's watch: record the pose, read the camera once (a live-like camera, two balls).
        LimelightBallFinder finder = new LimelightBallFinder(new LiveCamera(), System::nanoTime);
        PoseHistory history = new PoseHistory();
        history.record(System.nanoTime(), POSE);
        BallFinder.Watch watch = finder.watch(history);
        long worst = 0;
        long total = 0;
        int loops = 60;
        for (int i = 0; i < loops; i++) {
            Thread.sleep(10);
            long a = System.nanoTime();
            history.record(a, POSE);
            watch.poll();
            watch.balls();
            long b = System.nanoTime() - a;
            worst = Math.max(worst, b);
            total += b;
        }
        System.out.printf(java.util.Locale.US, "LimelightBallFinder watch: %d loops, %d frames, %d balls; worst loop"
                + " %.3f ms, mean %.3f ms%n", loops, watch.frames(), watch.balls().size(), worst / 1e6,
                total / 1e6 / loops);
        assertEquals(2, watch.balls().size());
        assertTrue("worst " + worst / 1e6 + " ms", worst < 20e6);
    }

    /** The angular width (deg) one ball of radius BALL_RADIUS_IN subtends at the ball seen at (tx, ty) from POSE. */
    private static double oneBallWidthDeg(double tx, double ty) {
        FloorBall b = BallGeometry.toField(tx, ty, POSE);
        double lensX = POSE.x() + BallGeometry.CAM_FORWARD_IN * Math.cos(POSE.heading());
        double lensY = POSE.y() + BallGeometry.CAM_FORWARD_IN * Math.sin(POSE.heading());
        double ground = Math.hypot(b.x - lensX, b.y - lensY);
        double d = Math.hypot(ground, BallGeometry.CAM_HEIGHT_IN - BallGeometry.BALL_RADIUS_IN);
        return 2 * Math.toDegrees(Math.atan(BallGeometry.BALL_RADIUS_IN / d));
    }

    @Test
    public void aBoxOneBallWideIsOneBall() {
        double[] a = BallGeometry.toAngles(new FloorBall(110, 70), POSE);
        List<double[]> out = LimelightBallFinder.split(a[0], a[1], 0.8, oneBallWidthDeg(a[0], a[1]));
        assertEquals(1, out.size());
        assertEquals(a[0], out.get(0)[0], 1e-12);
        assertEquals(1, LimelightBallFinder.split(a[0], a[1], 0.8, 1.4 * oneBallWidthDeg(a[0], a[1])).size());
        assertEquals(1, LimelightBallFinder.split(a[0], a[1], 0.8, Double.NaN).size());
    }

    @Test
    public void aBoxTwoBallsWideIsTwoBallsSideBySide() {
        for (double y : new double[] {55, 70, 85}) {
            double[] a = BallGeometry.toAngles(new FloorBall(110, y), POSE);
            // Two touching balls side by side: the box spans four radii.
            double d = Math.hypot(y - POSE.y() - BallGeometry.CAM_FORWARD_IN,
                    BallGeometry.CAM_HEIGHT_IN - BallGeometry.BALL_RADIUS_IN);
            double width = 2 * Math.toDegrees(Math.atan(2 * BallGeometry.BALL_RADIUS_IN / d));
            List<double[]> out = LimelightBallFinder.split(a[0], a[1], 0.8, width);
            assertEquals("y " + y, 2, out.size());
            FloorBall p = BallGeometry.toField(out.get(0)[0], out.get(0)[1], POSE);
            FloorBall q = BallGeometry.toField(out.get(1)[0], out.get(1)[1], POSE);
            double apart = Math.hypot(p.x - q.x, p.y - q.y);
            assertEquals("y " + y + ": " + apart + " in apart", 2 * BallGeometry.BALL_RADIUS_IN, apart, 0.4);
            assertEquals(0.8, out.get(0)[2], 1e-12);
        }
    }

    @Test
    public void theBoxWidthComesFromItsCornersInPixels() {
        // Centred box 64 px wide on a 640 px, 54.5 deg wide image: about 5.5 deg.
        List<List<Double>> corners = Arrays.asList(Arrays.asList(288.0, 200.0), Arrays.asList(352.0, 200.0),
                Arrays.asList(352.0, 260.0), Arrays.asList(288.0, 260.0));
        double f = 320 / Math.tan(Math.toRadians(LimelightBallFinder.HFOV_DEG / 2));
        assertEquals(2 * Math.toDegrees(Math.atan(32 / f)), LimelightBallFinder.boxWidthDeg(corners), 1e-9);
        assertTrue(Double.isNaN(LimelightBallFinder.boxWidthDeg(null)));
        assertTrue(Double.isNaN(LimelightBallFinder.boxWidthDeg(Collections.<List<Double>>emptyList())));
    }

    @Test
    public void aWideBoxInAWatchIsTwoBallsAndSaysSo() {
        double[] a = BallGeometry.toAngles(new FloorBall(110, 70), POSE);
        double d = Math.hypot(70 - POSE.y() - BallGeometry.CAM_FORWARD_IN,
                BallGeometry.CAM_HEIGHT_IN - BallGeometry.BALL_RADIUS_IN);
        double width = 2 * Math.toDegrees(Math.atan(2 * BallGeometry.BALL_RADIUS_IN / d));
        List<LimelightBallFinder.Frame> f = new ArrayList<>();
        for (int i = 0; i < 5; i++) {
            f.add(frame(10 + i, 5, 20, LimelightBallFinder.PIPELINE,
                    new LimelightBallFinder.Detection(LimelightBallFinder.BALL_CLASS, a[0], a[1], 0.8, width)));
        }
        Script s = new Script(f);
        BallFinder.Watch watch = new LimelightBallFinder(s, () -> s.clock[0]).watch(still(POSE));
        pollTimes(watch, 5);
        assertEquals(2, watch.balls().size());
        assertTrue(watch.lines().toString(), watch.lines().get(1).contains("wide box -> 2: 5"));
    }

    /** Fix 8: the angle (deg) one ball spans at (tx, ty) seen from POSE: 2 asin(R / 3-D distance from the lens). */
    private static double oneBallDeg(double tx, double ty) {
        FloorBall b = BallGeometry.toField(tx, ty, POSE);
        double lensX = POSE.x() + BallGeometry.CAM_FORWARD_IN * Math.cos(POSE.heading());
        double lensY = POSE.y() + BallGeometry.CAM_FORWARD_IN * Math.sin(POSE.heading());
        double d = Math.hypot(Math.hypot(b.x - lensX, b.y - lensY),
                BallGeometry.CAM_HEIGHT_IN - BallGeometry.BALL_RADIUS_IN);
        return 2 * Math.toDegrees(Math.asin(BallGeometry.BALL_RADIUS_IN / d));
    }

    /** A detector box round the ball at (110, y) from POSE, w x h in ball units (one ball's angle at that range). */
    private static List<double[]> box(double y, double w, double h) {
        double[] a = BallGeometry.toAngles(new FloorBall(110, y), POSE);
        double one = oneBallDeg(a[0], a[1]);
        return LimelightBallFinder.split(a[0], a[1], 0.8, w * one, h * one);
    }

    @Test
    public void aSingleBallBoxIsOneBallAtEveryRangeWithRatiosNearOne() {
        for (double y : new double[] {45, 55, 70, 85, 100}) {
            double[] a = BallGeometry.toAngles(new FloorBall(110, y), POSE);
            double one = oneBallDeg(a[0], a[1]);
            double[] r = LimelightBallFinder.boxRatios(a[0], a[1], one, one);
            assertEquals("y " + y, 1.0, r[0], 1e-9);
            assertEquals("y " + y, 1.0, r[1], 1e-9);
            List<double[]> out = box(y, 1, 1);
            assertEquals("y " + y, 1, out.size());
            assertEquals(a[0], out.get(0)[0], 1e-12);
            assertEquals(a[1], out.get(0)[1], 1e-12);
        }
    }

    @Test
    public void aSlightlyLooseSingleBoxIsOneBall() {
        for (double y : new double[] {45, 70, 100}) {
            assertEquals("y " + y, 1, box(y, 1.2, 1.2).size());
            assertEquals("y " + y, 1, box(y, 1.5, 1.0).size());
            assertEquals("y " + y, 1, box(y, 1.0, 1.5).size());
        }
    }

    @Test
    public void aFrontBackPairsTallBoxIsTwoBallsOneBehindTheOther() {
        // A nominal tall box (1.0 x 1.8 balls): same tx, ty -/+ (height - one) / 2.
        for (double y : new double[] {45, 70}) {
            double[] a = BallGeometry.toAngles(new FloorBall(110, y), POSE);
            double one = oneBallDeg(a[0], a[1]);
            List<double[]> out = box(y, 1.0, 1.8);
            assertEquals("y " + y, 2, out.size());
            assertEquals(a[0], out.get(0)[0], 1e-12);
            assertEquals(a[0], out.get(1)[0], 1e-12);
            assertEquals(0.8 * one, Math.abs(out.get(0)[1] - out.get(1)[1]), 1e-9);
            assertEquals(a[1], (out.get(0)[1] + out.get(1)[1]) / 2, 1e-9);
            assertEquals(0.8, out.get(1)[2], 1e-12);
            FloorBall p = BallGeometry.toField(out.get(0)[0], out.get(0)[1], POSE);
            FloorBall q = BallGeometry.toField(out.get(1)[0], out.get(1)[1], POSE);
            assertNotNull(p);
            assertNotNull(q);
            assertEquals("same column", p.x, q.x, 1e-6);
            assertTrue("y " + y + ": one behind the other", Math.abs(p.y - q.y) > 1);
        }
        // A tall box with no known width is still split, vertically (never tx +- NaN).
        double[] a = BallGeometry.toAngles(new FloorBall(110, 70), POSE);
        List<double[]> out = LimelightBallFinder.split(a[0], a[1], 0.8, Double.NaN, 2 * oneBallDeg(a[0], a[1]));
        assertEquals(2, out.size());
        assertEquals(a[0], out.get(0)[0], 1e-12);
        assertTrue(Double.isFinite(out.get(0)[1]) && Double.isFinite(out.get(1)[1]));
    }

    @Test
    public void aDiagonalTouchingPairIsTwoBallsSideBySide() {
        // The robot report: about 1.5 balls wide x 1.4 tall (area 2.1): neither wide nor tall enough alone.
        for (double y : new double[] {45, 70, 100}) {
            double[] a = BallGeometry.toAngles(new FloorBall(110, y), POSE);
            double one = oneBallDeg(a[0], a[1]);
            List<double[]> out = box(y, 1.5, 1.4);
            assertEquals("y " + y, 2, out.size());
            // Width has the bigger excess: tx -/+ (width - one) / 2, same ty (the diagonal is not knowable).
            assertEquals(a[0] - 0.25 * one, out.get(0)[0], 1e-9);
            assertEquals(a[0] + 0.25 * one, out.get(1)[0], 1e-9);
            assertEquals(a[1], out.get(0)[1], 1e-12);
            assertEquals(a[1], out.get(1)[1], 1e-12);
        }
    }

    /**
     * The box the detector draws round two touching balls one behind the other, the near one at (110, y): from the
     * near ball's bottom edge to the far ball's top edge, as wide as the near ball. {tx, ty, width, height}.
     */
    private static double[] frontBackBox(double y) {
        double[] n = BallGeometry.toAngles(new FloorBall(110, y), POSE);
        double[] f = BallGeometry.toAngles(new FloorBall(110, y + 2 * BallGeometry.BALL_RADIUS_IN), POSE);
        double bottom = n[1] - oneBallDeg(n[0], n[1]) / 2;
        double top = f[1] + oneBallDeg(f[0], f[1]) / 2;
        return new double[] {n[0], (bottom + top) / 2, oneBallDeg(n[0], n[1]), top - bottom};
    }

    @Test
    public void aRealFrontBackPairSplitsIntoTwoBallsAboutOneBallApart() {
        // The real box is barely taller than one ball (the far ball shows a sliver), so TALL_BOX_FACTOR 1.6 does not
        // fire on it; lowered here only to test where the two balls land.
        double saved = LimelightBallFinder.TALL_BOX_FACTOR;
        LimelightBallFinder.TALL_BOX_FACTOR = 1.05;
        try {
            for (double y : new double[] {70, 100}) {
                double[] b = frontBackBox(y);
                List<double[]> out = LimelightBallFinder.split(b[0], b[1], 0.8, b[2], b[3]);
                assertEquals("y " + y, 2, out.size());
                FloorBall p = BallGeometry.toField(out.get(0)[0], out.get(0)[1], POSE);
                FloorBall q = BallGeometry.toField(out.get(1)[0], out.get(1)[1], POSE);
                assertNotNull("y " + y, p);
                assertNotNull("y " + y, q);
                double apart = Math.hypot(p.x - q.x, p.y - q.y);
                assertEquals("y " + y + ": " + apart + " in apart", 2 * BallGeometry.BALL_RADIUS_IN, apart, 1.0);
                FloorBall near = p.y < q.y ? p : q;
                FloorBall far = p.y < q.y ? q : p;
                assertEquals("y " + y + " near", y, near.y, 1.0);
                assertEquals("y " + y + " far", y + 2 * BallGeometry.BALL_RADIUS_IN, far.y, 1.0);
            }
        } finally {
            LimelightBallFinder.TALL_BOX_FACTOR = saved;
        }
        // With the factor as shipped the same box is one ball (see the Fix 8 report).
        double[] b = frontBackBox(70);
        assertEquals(1, LimelightBallFinder.split(b[0], b[1], 0.8, b[2], b[3]).size());
    }

    @Test
    public void aSplitNeverLosesItsFarHalfPastMaxRange() {
        // A tall box whose centre is just inside MAX_RANGE_IN: the far half would land past it.
        double y = POSE.y() + BallGeometry.CAM_FORWARD_IN + BallGeometry.MAX_RANGE_IN - 1;
        double[] a = BallGeometry.toAngles(new FloorBall(110, y), POSE);
        double one = oneBallDeg(a[0], a[1]);
        assertNull("the far half is past range", BallGeometry.toField(a[0], a[1] + 0.4 * one, POSE));
        List<double[]> out = box(y, 1.0, 1.8);
        assertEquals(2, out.size());
        for (double[] o : out) {
            assertNotNull(BallGeometry.toField(o[0], o[1], POSE));
            assertEquals(a[1] - 0.4 * one, o[1], 1e-9);
        }
        // In a watch it stays two balls.
        List<LimelightBallFinder.Frame> f = new ArrayList<>();
        for (int i = 0; i < 5; i++) {
            f.add(frame(10 + i, 5, 20, LimelightBallFinder.PIPELINE, new LimelightBallFinder.Detection(
                    LimelightBallFinder.BALL_CLASS, a[0], a[1], 0.8, one, 1.8 * one)));
        }
        Script s = new Script(f);
        BallFinder.Watch watch = new LimelightBallFinder(s, () -> s.clock[0]).watch(still(POSE));
        pollTimes(watch, 5);
        assertEquals(watch.lines().toString(), 2, watch.balls().size());
    }

    @Test
    public void aBoxIsNeverMoreThanTwoBalls() {
        assertEquals(2, box(70, 3, 3).size());
        assertEquals(2, box(70, 1, 4).size());
        assertEquals(2, box(70, 4, 1).size());
    }

    @Test
    public void theBoxHeightComesFromItsCornersInPixels() {
        // Centred box 60 px tall on a 480 px, 42 deg tall image.
        List<List<Double>> corners = Arrays.asList(Arrays.asList(288.0, 210.0), Arrays.asList(352.0, 210.0),
                Arrays.asList(352.0, 270.0), Arrays.asList(288.0, 270.0));
        double f = 240 / Math.tan(Math.toRadians(LimelightBallFinder.VFOV_DEG / 2));
        assertEquals(2 * Math.toDegrees(Math.atan(30 / f)), LimelightBallFinder.boxHeightDeg(corners), 1e-9);
        assertTrue(Double.isNaN(LimelightBallFinder.boxHeightDeg(null)));
        assertTrue(Double.isNaN(LimelightBallFinder.boxHeightDeg(Collections.<List<Double>>emptyList())));
    }

    @Test
    public void aDiagonalPairInAWatchAndALookIsTwoBallsAndShowsItsBoxRatios() {
        double[] a = BallGeometry.toAngles(new FloorBall(110, 70), POSE);
        double one = oneBallDeg(a[0], a[1]);
        List<LimelightBallFinder.Frame> f = new ArrayList<>();
        for (int i = 0; i < 5; i++) {
            f.add(frame(10 + i, 5, 20, LimelightBallFinder.PIPELINE, new LimelightBallFinder.Detection(
                    LimelightBallFinder.BALL_CLASS, a[0], a[1], 0.8, 1.5 * one, 1.4 * one)));
        }
        Script s = new Script(f);
        BallFinder.Watch watch = new LimelightBallFinder(s, () -> s.clock[0]).watch(still(POSE));
        pollTimes(watch, 5);
        assertEquals(2, watch.balls().size());
        String lines = watch.lines().toString();
        assertTrue(lines, watch.lines().get(1).contains("tall/area box -> 2: 5"));
        assertTrue(lines, !watch.lines().get(1).contains("wide box"));
        assertTrue(lines, watch.lines().get(2).contains("box 1.50 x 1.40"));
        assertTrue(lines, watch.lines().get(3).contains("box 1.50 x 1.40"));

        Script t = new Script(f);
        LimelightBallFinder looker = new LimelightBallFinder(t, () -> t.clock[0]);
        assertEquals(2, looker.look(POSE).size());
        assertTrue(looker.lastDetections().toString(), looker.lastDetections().toString().contains("box 1.50 x 1.40"));
    }

    @Test
    public void aBallWithNoBoxSizeShowsUnknownRatios() {
        Script s = new Script(script());
        BallFinder.Watch watch = new LimelightBallFinder(s, () -> s.clock[0]).watch(still(POSE));
        pollTimes(watch, 20);
        assertEquals(1, watch.balls().size());
        assertTrue(watch.lines().toString(), watch.lines().get(2).contains("box ?"));
    }

    @Test
    public void aClosedFinderWatchesNothing() {
        Script s = new Script(script());
        LimelightBallFinder finder = new LimelightBallFinder(s, () -> s.clock[0]);
        finder.close();
        BallFinder.Watch watch = finder.watch(still(POSE));
        pollTimes(watch, 10);
        assertEquals(0, s.reads);
        assertTrue(watch.balls().isEmpty());
    }

    @Test
    public void aClosedFinderIsDoneAtOnceWithNothing() {
        Script s = new Script(script());
        LimelightBallFinder finder = new LimelightBallFinder(s, () -> s.clock[0]);
        finder.close();
        List<FloorBall> balls = finder.startLook(POSE).poll();
        assertNotNull(balls);
        assertTrue(balls.isEmpty());
        assertEquals(0, s.reads);
    }

    // ---- Nectar (red_nectar, blue_nectar): kept apart from pollen, placed with its own 3.6 in size. ----

    private static LimelightBallFinder.Detection nectar(String cls, double tx, double ty, double conf) {
        return new LimelightBallFinder.Detection(cls, tx, ty, conf);
    }

    /** Five fresh frames: a pollen at (106, 60), a red nectar at (114, 52), a blue nectar at (100, 48). */
    private static List<LimelightBallFinder.Frame> nectarScript() {
        double[] p = BallGeometry.toAngles(new FloorBall(106, 60), POSE);
        double[] r = BallGeometry.toAngles(new FloorBall(114, 52), POSE, BallGeometry.NECTAR_RADIUS_IN);
        double[] b = BallGeometry.toAngles(new FloorBall(100, 48), POSE, BallGeometry.NECTAR_RADIUS_IN);
        List<LimelightBallFinder.Frame> f = new ArrayList<>();
        for (int i = 0; i < 5; i++) {
            f.add(frame(10 + i, 5, 20, LimelightBallFinder.PIPELINE, ball(p[0], p[1], 0.8),
                    nectar(LimelightBallFinder.RED_NECTAR_CLASS, r[0], r[1], 0.7),
                    nectar(LimelightBallFinder.BLUE_NECTAR_CLASS, b[0], b[1], 0.6),
                    nectar(LimelightBallFinder.BLUE_NECTAR_CLASS, -12, -9, 0.1)));
        }
        return f;
    }

    private static boolean has(List<FloorBall> balls, double x, double y, double within) {
        for (FloorBall b : balls) {
            if (Math.hypot(b.x - x, b.y - y) <= within) {
                return true;
            }
        }
        return false;
    }

    @Test
    public void aLookKeepsNectarApartPlacedWithTheNectarSize() {
        Script s = new Script(nectarScript());
        LimelightBallFinder finder = new LimelightBallFinder(s, () -> s.clock[0]);
        BallFinder.Look look = finder.startLook(POSE);
        List<FloorBall> pollen = null;
        while (pollen == null) {
            pollen = look.poll();
        }
        assertEquals(1, pollen.size());
        assertTrue(has(pollen, 106, 60, 1e-6));
        List<FloorBall> nectar = look.nectar();
        assertEquals("both colours, not the low-confidence box", 2, nectar.size());
        assertTrue(nectar.toString(), has(nectar, 114, 52, 1e-6));
        assertTrue(has(nectar, 100, 48, 1e-6));
        // Placed as a pollen it would be inches off: the size matters.
        double[] r = BallGeometry.toAngles(new FloorBall(114, 52), POSE, BallGeometry.NECTAR_RADIUS_IN);
        FloorBall asPollen = BallGeometry.toField(r[0], r[1], POSE);
        assertTrue(Math.hypot(asPollen.x - 114, asPollen.y - 52) > 0.5);
        assertTrue(finder.lastDetections().toString(), finder.lastDetections().get(0)
                .startsWith("5 frames, 5 boxes -> 1 balls"));
    }

    @Test
    public void aWatchKeepsNectarApartPlacedWithTheNectarSize() {
        Script s = new Script(nectarScript());
        BallFinder.Watch watch = new LimelightBallFinder(s, () -> s.clock[0]).watch(still(POSE));
        pollTimes(watch, 5);
        assertEquals(1, watch.balls().size());
        assertTrue(has(watch.balls(), 106, 60, 1e-6));
        assertEquals(2, watch.nectar().size());
        assertTrue(has(watch.nectar(), 114, 52, 1e-6));
        assertTrue(has(watch.nectar(), 100, 48, 1e-6));
        assertTrue(watch.lines().toString(), watch.lines().get(0).startsWith("5 frames, 5 boxes -> 1 balls"));
        assertTrue(watch.lines().toString(), watch.lines().toString().contains("nectar"));
    }

    @Test
    public void aPollenAndANectarAtTheSameSpotNeverMerge() {
        double[] a = BallGeometry.toAngles(new FloorBall(110, 60), POSE);
        List<LimelightBallFinder.Frame> f = new ArrayList<>();
        for (int i = 0; i < 5; i++) {
            f.add(frame(10 + i, 5, 20, LimelightBallFinder.PIPELINE, ball(a[0], a[1], 0.8),
                    nectar(LimelightBallFinder.RED_NECTAR_CLASS, a[0] + 0.3, a[1], 0.8)));
        }
        Script w = new Script(f);
        BallFinder.Watch watch = new LimelightBallFinder(w, () -> w.clock[0]).watch(still(POSE));
        pollTimes(watch, 5);
        assertEquals(1, watch.balls().size());
        assertEquals(1, watch.nectar().size());
        Script l = new Script(f);
        BallFinder.Look look = new LimelightBallFinder(l, () -> l.clock[0]).startLook(POSE);
        List<FloorBall> pollen = null;
        while (pollen == null) {
            pollen = look.poll();
        }
        assertEquals(1, pollen.size());
        assertEquals(1, look.nectar().size());
    }

    @Test
    public void aBoxOneNectarWideIsOneNectar() {
        // A box exactly one nectar across: about 1.29 pollen widths both ways (area 1.65), which must not split.
        double[] a = BallGeometry.toAngles(new FloorBall(110, 60), POSE, BallGeometry.NECTAR_RADIUS_IN);
        double one = LimelightBallFinder.oneBallDeg(a[0], a[1], BallGeometry.NECTAR_RADIUS_IN);
        assertEquals(1, LimelightBallFinder.split(a[0], a[1], 0.8, one * 1.1, one * 1.1,
                BallGeometry.NECTAR_RADIUS_IN).size());
        List<LimelightBallFinder.Frame> f = new ArrayList<>();
        for (int i = 0; i < 5; i++) {
            f.add(frame(10 + i, 5, 20, LimelightBallFinder.PIPELINE, new LimelightBallFinder.Detection(
                    LimelightBallFinder.BLUE_NECTAR_CLASS, a[0], a[1], 0.8, one * 1.1, one * 1.1)));
        }
        Script s = new Script(f);
        BallFinder.Watch watch = new LimelightBallFinder(s, () -> s.clock[0]).watch(still(POSE));
        pollTimes(watch, 5);
        assertEquals(1, watch.nectar().size());
        assertTrue(watch.balls().isEmpty());
    }

    @Test
    public void pollenPlacementIsUnchangedByTheRadiusParameter() {
        FloorBall a = BallGeometry.toField(3, -10, POSE);
        FloorBall b = BallGeometry.toField(3, -10, POSE, BallGeometry.BALL_RADIUS_IN);
        assertEquals(a.x, b.x, 0);
        assertEquals(a.y, b.y, 0);
        double[] t = BallGeometry.toAngles(a, POSE);
        double[] u = BallGeometry.toAngles(a, POSE, BallGeometry.BALL_RADIUS_IN);
        assertEquals(t[0], u[0], 0);
        assertEquals(t[1], u[1], 0);
    }

    @Test
    public void aBallWithItsBottomHiddenIsPlacedFromTheTopOfItsBox() {
        // (Off by default.) A ball 40 in ahead, lower half hidden: the box keeps its top edge, loses half its height.
        Pose robot = new Pose(0, 0, 0);
        FloorBall truth = new FloorBall(40, 3);
        double[] angles = BallGeometry.toAngles(truth, robot);
        double one = LimelightBallFinder.oneBallDeg(angles[0], angles[1]);
        double height = one / 2;
        double boxTy = angles[1] + one / 2 - height / 2;
        FloorBall naive = BallGeometry.toField(angles[0], boxTy, robot);
        assertTrue("the box centre alone reads far: " + naive.x, naive.x > truth.x + 4);
        double saved = LimelightBallFinder.OCCLUDED_HEIGHT_FACTOR;
        LimelightBallFinder.OCCLUDED_HEIGHT_FACTOR = 0.85;
        List<double[]> balls;
        try {
            balls = LimelightBallFinder.split(angles[0], boxTy, 0.9, one, height);
        } finally {
            LimelightBallFinder.OCCLUDED_HEIGHT_FACTOR = saved;
        }
        assertEquals(1, balls.size());
        FloorBall placed = BallGeometry.toField(balls.get(0)[0], balls.get(0)[1], robot);
        assertEquals(truth.x, placed.x, 0.5);
        assertEquals(truth.y, placed.y, 0.5);
    }

    @Test
    public void aWholeBallBoxIsNotMoved() {
        Pose robot = new Pose(0, 0, 0);
        double[] angles = BallGeometry.toAngles(new FloorBall(30, -2), robot);
        double one = LimelightBallFinder.oneBallDeg(angles[0], angles[1]);
        assertEquals(angles[1], LimelightBallFinder.unoccludedTy(angles[0], angles[1], one,
                BallGeometry.BALL_RADIUS_IN), 1e-12);
        assertEquals(angles[1], LimelightBallFinder.unoccludedTy(angles[0], angles[1], Double.NaN,
                BallGeometry.BALL_RADIUS_IN), 1e-12);
    }
}
