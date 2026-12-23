package org.firstinspires.ftc.teamcode.vision;

import com.pedropathing.math.Pose;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Supplier;

/** Test and sim stand-in for the Limelight: returns the balls the test placed. */
public class FakeBallFinder implements BallFinder {
    public final List<FloorBall> balls = new ArrayList<>();
    /** Nectar on the floor: watch() reports it as nectar() (tracked apart, placed with the nectar radius). */
    public final List<FloorBall> nectar = new ArrayList<>();
    public int looks = 0;
    public int closes = 0;
    public Pose lastPose = null;
    public boolean returnNull = false;
    public boolean throwOnLook = false;
    public boolean throwOnClose = false;
    /** Off: every ball is returned. On: only the balls the real camera could see (see inView). */
    public boolean cameraView = false;

    /** Half the horizontal field of view kept (degrees), a little inside the Limelight 3A's +-29.8. */
    public static final double VIEW_HALF_DEG = 27;
    /** Nearest ground range from the lens at which a ball centre is still in the picture. */
    public static final double MIN_RANGE_IN = 10.5;

    /** True if the ball is within the view cone from the lens (CAM_FORWARD_IN ahead of the centre) and range. */
    public static boolean inView(Pose robot, FloorBall ball) {
        double lensX = robot.x() + BallGeometry.CAM_FORWARD_IN * Math.cos(robot.heading());
        double lensY = robot.y() + BallGeometry.CAM_FORWARD_IN * Math.sin(robot.heading());
        double dx = ball.x - lensX;
        double dy = ball.y - lensY;
        double range = Math.hypot(dx, dy);
        double bearing = Math.atan2(dy, dx) - robot.heading();
        bearing = Math.atan2(Math.sin(bearing), Math.cos(bearing));
        return range >= MIN_RANGE_IN && range <= BallGeometry.MAX_RANGE_IN
                && Math.abs(bearing) <= Math.toRadians(VIEW_HALF_DEG);
    }

    /**
     * Touching clusters (Fix 9, the robot report): each is seen as ONE ball at its middle while the lens is farther
     * than revealRangeIn from that middle, and as its own balls once closer (the detector splits it up close).
     */
    public final List<List<FloorBall>> clusters = new ArrayList<>();
    /** Lens-to-cluster-middle range under which a cluster shows its balls, inches. */
    public double revealRangeIn = 30;

    /** The balls as the camera at this pose would report them: balls, then each cluster (one or its balls). */
    public List<FloorBall> visible(Pose robot) {
        List<FloorBall> out = new ArrayList<>(balls);
        double lensX = robot.x() + BallGeometry.CAM_FORWARD_IN * Math.cos(robot.heading());
        double lensY = robot.y() + BallGeometry.CAM_FORWARD_IN * Math.sin(robot.heading());
        for (List<FloorBall> c : clusters) {
            FloorBall mid = middle(c);
            if (Math.hypot(mid.x - lensX, mid.y - lensY) > revealRangeIn) {
                out.add(mid);
            } else {
                out.addAll(c);
            }
        }
        return out;
    }

    /** A cluster's middle (the mean of its balls). */
    public static FloorBall middle(List<FloorBall> c) {
        double x = 0;
        double y = 0;
        for (FloorBall b : c) {
            x += b.x;
            y += b.y;
        }
        return new FloorBall(x / c.size(), y / c.size());
    }

    /** startLook(): polls a look takes to finish (1 = done on the first poll). */
    public int pollsPerLook = 1;
    /** Polls of incremental looks so far. */
    public int polls = 0;

    /** Done after pollsPerLook polls; the look itself (look(pose)) runs on the last of them. */
    @Override
    public Look startLook(final Pose robotPose) {
        final int[] left = {Math.max(1, pollsPerLook)};
        final List<List<FloorBall>> done = new ArrayList<>();
        return () -> {
            polls++;
            if (!done.isEmpty()) {
                return done.get(0);
            }
            if (--left[0] > 0) {
                return null;
            }
            List<FloorBall> balls = look(robotPose);
            if (balls == null) {
                balls = new ArrayList<>();
            }
            done.add(balls);
            return balls;
        };
    }

    /**
     * watch(): the camera's latency, ms (opt-in; 0 = a frame shows the world at the poll). A frame reports what the
     * camera saw latencyMs ago from the true pose then.
     */
    public double latencyMs = 0;
    /** watch(): a new frame is captured every frameMs (0 = one each poll). The newest delivered frame is read. */
    public double frameMs = 0;
    /** watch(): the robot's true pose (null = the newest pose in the history the watch is given). */
    public Supplier<Pose> truePose = null;
    /**
     * watch(): place each frame as if captured when it is read (the old pose-at-poll rule), to show what the capture
     * time is worth. Off by default.
     */
    public boolean captureIsPoll = false;
    /** Polls of watches so far, and frames they produced. */
    public int watchPolls = 0;
    public int watchFrames = 0;

    /**
     * A camera model behind the real capture-time pipeline (BallTracker): each poll records the true pose, then reads
     * the newest frame delivered by now (captured at a multiple of frameMs, delivered latencyMs later) if it is new.
     * With cameraView on, the frame is the boxes {tx, ty} (BallGeometry.toAngles) of the balls in view from the true
     * pose AT CAPTURE, and BallTracker places them with the robot's pose history at the capture time; with it off, the
     * balls themselves (no angles: some are outside any camera's view).
     */
    @Override
    public Watch watch(final PoseHistory history) {
        final long began = System.nanoTime();
        final PoseHistory truth = new PoseHistory();
        final BallTracker tracker = new BallTracker(history, began);
        final BallTracker nectarTracker = new BallTracker(history, began, BallGeometry.NECTAR_RADIUS_IN);
        final long[] lastCapture = {Long.MIN_VALUE};
        return new Watch() {
            @Override
            public void poll() {
                watchPolls++;
                long now = System.nanoTime();
                Pose pose = truePose != null ? truePose.get() : history.poseAt(history.newestNs());
                truth.record(now, pose);
                if (throwOnLook) {
                    throw new IllegalStateException("limelight gone");
                }
                if (returnNull) {
                    return;
                }
                long latency = (long) (latencyMs * 1e6);
                long capture = now - latency;
                if (frameMs > 0) {
                    long period = (long) (frameMs * 1e6);
                    capture = began + Math.floorDiv(capture - began, period) * period;
                }
                if (capture <= lastCapture[0] || truth.isEmpty() || capture < truth.oldestNs()) {
                    return;
                }
                lastCapture[0] = capture;
                watchFrames++;
                Pose then = truth.poseAt(capture);
                List<FloorBall> shown = visible(then);
                if (!cameraView) {
                    tracker.addPlaced(capture, shown);
                    nectarTracker.addPlaced(capture, nectar);
                    return;
                }
                List<double[]> nectarBoxes = new ArrayList<>();
                for (FloorBall n : nectar) {
                    if (inView(then, n)) {
                        double[] a = BallGeometry.toAngles(n, then, BallGeometry.NECTAR_RADIUS_IN);
                        if (a != null) {
                            nectarBoxes.add(new double[] {a[0], a[1], 0.9});
                        }
                    }
                }
                nectarTracker.addFrame(captureIsPoll ? now : capture, nectarBoxes);
                List<double[]> boxes = new ArrayList<>();
                for (FloorBall ball : shown) {
                    if (inView(then, ball)) {
                        double[] a = BallGeometry.toAngles(ball, then);
                        if (a != null) {
                            boxes.add(new double[] {a[0], a[1], 0.9});
                        }
                    }
                }
                tracker.addFrame(captureIsPoll ? now : capture, boxes);
            }

            @Override
            public List<FloorBall> balls() {
                return tracker.balls();
            }

            @Override
            public List<FloorBall> nectar() {
                return nectarTracker.balls();
            }

            @Override
            public int frames() {
                return tracker.frames();
            }

            @Override
            public List<String> lines() {
                List<String> lines = new ArrayList<>();
                lines.add(String.format(java.util.Locale.US, "%d frames (%d blurred, %d too old) -> %d balls",
                        tracker.frames(), tracker.blurred(), tracker.tooOld(), tracker.balls().size()));
                return lines;
            }
        };
    }

    @Override
    public List<FloorBall> look(Pose robotPose) {
        looks++;
        lastPose = robotPose;
        if (throwOnLook) {
            throw new IllegalStateException("limelight gone");
        }
        if (returnNull) {
            return null;
        }
        List<FloorBall> out = new ArrayList<>();
        for (FloorBall ball : visible(robotPose)) {
            if (!cameraView || inView(robotPose, ball)) {
                out.add(ball);
            }
        }
        return out;
    }

    @Override
    public void close() {
        closes++;
        if (throwOnClose) {
            throw new IllegalStateException("close failed");
        }
    }

    @Override
    public String problem() {
        return "";
    }
}
