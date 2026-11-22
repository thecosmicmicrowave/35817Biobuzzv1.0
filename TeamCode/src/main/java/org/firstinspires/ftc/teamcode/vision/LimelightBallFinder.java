package org.firstinspires.ftc.teamcode.vision;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import java.util.function.LongSupplier;

/**
 * The Limelight 3A on the chassis running a pollen detector (pipeline PIPELINE, class BALL_CLASS). A look reads up
 * to FRAMES new results (at most LOOK_TIMEOUT_MS; the robot should be still), fuses the confident pollen boxes across
 * frames in camera angles (DetectionFuser: one ball per track, tracks seen in under MIN_SEEN_FRACTION of the frames
 * dropped), then places each ball on the field with BallGeometry. startLook() spreads it over loops (one result read
 * per poll, never sleeping); look() is the same look, blocking. watch() looks while the robot moves: each result is
 * placed with the pose at its capture time and fused in field inches (BallTracker). Opened by autos only; a missing or
 * failing device gives a no-camera finder instead.
 */
@Configurable
public final class LimelightBallFinder implements BallFinder {

    public static String DEVICE_NAME = "limelight";
    public static int PIPELINE = 0;
    /** Hive Vision v2.0.0 labels.txt: yellow_pollen, red_nectar, blue_nectar. */
    public static String BALL_CLASS = "yellow_pollen";
    /** Detector confidence cutoff (Hive Vision suggests 0.30-0.40 on the dashboard; far balls score low). */
    public static double MIN_CONFIDENCE = 0.35;
    public static int FRAMES = 5;
    /** The neural detector is slow (often 100+ ms capture to hub, ~10-20 fps): room for MIN_FRAMES fresh frames. */
    public static double LOOK_TIMEOUT_MS = 600;
    /** Results that sat on the Control Hub longer than this (getStaleness) are skipped. */
    public static double MAX_STALENESS_MS = 100;
    /** A box within this many degrees of a ball's mean angle in the next frame is the same ball. */
    public static double MATCH_DEG = 2.0;
    /** A ball must show in at least this share of the frames read (0.6 of 5 = 3) or it is a false detection. */
    public static double MIN_SEEN_FRACTION = 0.4;
    /** A frame may be up to this much older than the time since look() began and still count as captured after it. */
    public static double FRESH_SLACK_MS = 10;
    /** A look that read fewer frames than this (timeout) sees no balls: too few to tell a ball from a flicker. */
    public static int MIN_FRAMES = 3;

    /**
     * Use a result only if it reached the hub recently (hub staleness within MAX_STALENESS_MS) and the camera captured
     * it after look() began (capture age within elapsed + FRESH_SLACK_MS): older frames may be from before the robot
     * settled. The capture age includes the camera's own latency, so it is not held to MAX_STALENESS_MS.
     */
    static boolean fresh(double hubStalenessMs, double captureAgeMs, double elapsedMs) {
        return hubStalenessMs <= MAX_STALENESS_MS && captureAgeMs <= elapsedMs + FRESH_SLACK_MS;
    }

    /** The blocking look() waits this long after a read that brought nothing new. */
    private static final long POLL_SLEEP_MS = 5;

    /** One detector box of a result. */
    static final class Detection {
        final String className;
        final double tx;
        final double ty;
        final double confidence;

        Detection(String className, double tx, double ty, double confidence) {
            this.className = className;
            this.tx = tx;
            this.ty = ty;
            this.confidence = confidence;
        }
    }

    /** What a look needs from one Limelight result. */
    static final class Frame {
        /** The Limelight's own timestamp (a repeat = the same result). */
        final double timestamp;
        /** ms since the Control Hub received it (LLResult.getStaleness). */
        final double staleness;
        /** Capture + targeting + parse latency, ms: capture age = staleness + latency. */
        final double latency;
        final int pipeline;
        final boolean valid;
        final List<Detection> detections;

        Frame(double timestamp, double staleness, double latency, int pipeline, boolean valid,
              List<Detection> detections) {
            this.timestamp = timestamp;
            this.staleness = staleness;
            this.latency = latency;
            this.pipeline = pipeline;
            this.valid = valid;
            this.detections = detections;
        }
    }

    /** The camera as a look sees it (the Limelight, or a script in tests). */
    interface Source {
        /** The latest result, or null. */
        Frame latest();

        void switchPipeline(int pipeline);

        void stop();

        boolean connected();
    }

    private final Source source;
    private final LongSupplier clock;
    private boolean closed = false;
    private List<String> lastDetections = Collections.emptyList();
    private List<double[]> lastAngles = Collections.emptyList();

    /** Tests: a scripted source and clock (ns). */
    LimelightBallFinder(Source source, LongSupplier clock) {
        this.source = source;
        this.clock = clock;
    }

    private LimelightBallFinder(final Limelight3A limelight) {
        this(new Source() {
            @Override
            public Frame latest() {
                LLResult r = limelight.getLatestResult();
                if (r == null) {
                    return null;
                }
                List<Detection> dets = new ArrayList<>();
                if (r.isValid()) {
                    for (LLResultTypes.DetectorResult d : r.getDetectorResults()) {
                        dets.add(new Detection(d.getClassName(), d.getTargetXDegrees(), d.getTargetYDegrees(),
                                d.getConfidence()));
                    }
                }
                return new Frame(r.getTimestamp(), r.getStaleness(),
                        r.getCaptureLatency() + r.getTargetingLatency() + r.getParseLatency(), r.getPipelineIndex(),
                        r.isValid(), dets);
            }

            @Override
            public void switchPipeline(int pipeline) {
                limelight.pipelineSwitch(pipeline);
            }

            @Override
            public void stop() {
                limelight.stop();
            }

            @Override
            public boolean connected() {
                return limelight.isConnected();
            }
        }, System::nanoTime);
    }

    /** The finder, or a no-camera finder saying why it could not open. Never throws. */
    public static BallFinder open(HardwareMap hardwareMap) {
        try {
            Limelight3A limelight = hardwareMap.tryGet(Limelight3A.class, DEVICE_NAME);
            if (limelight == null) {
                return BallFinder.missing("no Limelight named \"" + DEVICE_NAME + "\" in the robot config");
            }
            limelight.pipelineSwitch(PIPELINE);
            limelight.start();
            return new LimelightBallFinder(limelight);
        } catch (RuntimeException | LinkageError e) {
            return BallFinder.missing("Limelight did not open: "
                    + (e.getMessage() != null ? e.getMessage() : e.toString()));
        }
    }

    @Override
    public List<FloorBall> look(Pose robotPose) {
        LimelightLook look = new LimelightLook(robotPose);
        List<FloorBall> balls;
        while ((balls = look.poll()) == null) {
            if (look.idle) {
                sleep();
            }
        }
        return balls;
    }

    @Override
    public Look startLook(Pose robotPose) {
        return new LimelightLook(robotPose);
    }

    /**
     * One look, one result read per poll. Reads until FRAMES fresh results on PIPELINE were taken, LOOK_TIMEOUT_MS
     * passed, the thread was interrupted, or a read failed; then fuses and places the balls (the pose given at the
     * start) and records the telemetry lines.
     */
    private final class LimelightLook implements Look {
        private final Pose robotPose;
        private final List<List<double[]>> boxes = new ArrayList<>();
        private final List<String> failures = new ArrayList<>();
        private final long began;
        private final long deadline;
        private int detections;
        private double lastStamp = Double.NaN;
        private int frames;
        private int stale;
        private int beforeLook;
        private int wrongPipeline;
        private double latency = Double.NaN;
        private List<FloorBall> result;
        /** The last poll read nothing new (the blocking look waits a little before the next read). */
        boolean idle;

        LimelightLook(Pose robotPose) {
            this.robotPose = robotPose;
            began = clock.getAsLong();
            deadline = began + (long) (LOOK_TIMEOUT_MS * 1e6);
        }

        @Override
        public List<FloorBall> poll() {
            if (result != null) {
                return result;
            }
            idle = false;
            if (closed) {
                result = new ArrayList<>();
                lastDetections = new ArrayList<>();
                return result;
            }
            if (frames >= Math.max(1, FRAMES) || clock.getAsLong() >= deadline
                    || Thread.currentThread().isInterrupted()) {
                return finish();
            }
            try {
                Frame f = source.latest();
                if (f == null || f.timestamp == lastStamp) {
                    idle = true;
                    return null;
                }
                lastStamp = f.timestamp;
                double age = f.staleness + f.latency;
                latency = f.latency;
                if (!fresh(f.staleness, age, (clock.getAsLong() - began) / 1e6)) {
                    if (f.staleness > MAX_STALENESS_MS) {
                        stale++;
                    } else {
                        beforeLook++;
                    }
                    idle = true;
                    return null;
                }
                if (f.pipeline != PIPELINE) {
                    wrongPipeline++;
                    // The camera fell back to another pipeline (reboot, web UI): switch back, skip this frame.
                    source.switchPipeline(PIPELINE);
                    return null;
                }
                frames++;
                List<double[]> frame = new ArrayList<>();
                boxes.add(frame);
                if (f.valid) {
                    for (Detection d : f.detections) {
                        if (!BALL_CLASS.equals(d.className) || d.confidence < MIN_CONFIDENCE) {
                            continue;
                        }
                        frame.add(new double[] {d.tx, d.ty, d.confidence});
                        detections++;
                    }
                }
                return frames >= Math.max(1, FRAMES) ? finish() : null;
            } catch (RuntimeException | LinkageError e) {
                failures.add("Limelight read failed: " + e);
                return finish();
            }
        }

        private List<FloorBall> finish() {
            List<FloorBall> balls = new ArrayList<>();
            List<String> lines = new ArrayList<>(failures);
            List<double[]> fused = fuseFrames(boxes);
            lastAngles = fused;
            lines.add(0, String.format(Locale.US, "%d frames, %d boxes -> %d balls%s", boxes.size(), detections,
                    fused.size(), boxes.size() < MIN_FRAMES
                            ? String.format(Locale.US, " (too few frames: need %d)", MIN_FRAMES) : ""));
            lines.add(1, String.format(Locale.US, "skipped: %d from before the look, %d stale on hub, %d wrong"
                    + " pipeline; camera latency %s", beforeLook, stale, wrongPipeline,
                    Double.isNaN(latency) ? "no result" : String.format(Locale.US, "%.0f ms", latency)));
            double farthest = -1;
            for (double[] angle : fused) {
                FloorBall ball = BallGeometry.toField(angle[0], angle[1], robotPose);
                String where = "off the floor / too far";
                if (ball != null) {
                    double range = Math.hypot(ball.x - robotPose.x(), ball.y - robotPose.y());
                    farthest = Math.max(farthest, range);
                    where = String.format(Locale.US, "(%.1f, %.1f) %.0f in away", ball.x, ball.y, range);
                }
                lines.add(String.format(Locale.US, "tx %.1f  ty %.1f  seen %d/%d  conf %.2f  -> %s", angle[0],
                        angle[1], (int) angle[2], boxes.size(), angle[3], where));
                if (ball != null) {
                    balls.add(ball);
                }
            }
            lines.add(1, farthest < 0 ? "farthest ball: none" : String.format(Locale.US, "farthest ball: %.0f in",
                    farthest));
            lastDetections = lines;
            result = balls;
            return result;
        }
    }

    @Override
    public Watch watch(PoseHistory history) {
        return new LimelightWatch(history);
    }

    /**
     * Looking while moving, one result read per poll. The same freshness (captured after the watch began), staleness,
     * pipeline, class and confidence rules as a look; each accepted result is placed with the robot pose at its
     * capture time (hub receipt - staleness - capture/targeting/parse latency) and fused in field inches by
     * BallTracker (which also drops blurred frames). No frame cap and no timeout: it runs until the caller stops
     * polling it.
     */
    private final class LimelightWatch implements Watch {
        private final BallTracker tracker;
        private final long began;
        private double lastStamp = Double.NaN;
        private int stale;
        private int beforeLook;
        private int wrongPipeline;
        private int failures;
        private double latency = Double.NaN;

        LimelightWatch(PoseHistory history) {
            began = clock.getAsLong();
            tracker = new BallTracker(history, began);
        }

        @Override
        public void poll() {
            if (closed) {
                return;
            }
            try {
                Frame f = source.latest();
                if (f == null || f.timestamp == lastStamp) {
                    return;
                }
                lastStamp = f.timestamp;
                latency = f.latency;
                if (f.staleness > MAX_STALENESS_MS) {
                    stale++;
                    return;
                }
                long capture = clock.getAsLong() - (long) ((f.staleness + f.latency) * 1e6);
                if (capture < began - (long) (FRESH_SLACK_MS * 1e6)) {
                    // The same rule as a look's fresh(): captured before the watch began.
                    beforeLook++;
                    return;
                }
                if (f.pipeline != PIPELINE) {
                    wrongPipeline++;
                    source.switchPipeline(PIPELINE);
                    return;
                }
                List<double[]> boxes = new ArrayList<>();
                if (f.valid) {
                    for (Detection d : f.detections) {
                        if (BALL_CLASS.equals(d.className) && d.confidence >= MIN_CONFIDENCE) {
                            boxes.add(new double[] {d.tx, d.ty, d.confidence});
                        }
                    }
                }
                if (tracker.addFrame(capture, boxes) == BallTracker.TOO_OLD) {
                    beforeLook++;
                }
            } catch (RuntimeException | LinkageError e) {
                failures++;
            }
        }

        @Override
        public List<FloorBall> balls() {
            return tracker.balls();
        }

        @Override
        public int frames() {
            return tracker.frames();
        }

        @Override
        public List<String> lines() {
            List<String> lines = new ArrayList<>();
            List<double[]> tracks = tracker.tracks();
            lines.add(String.format(Locale.US, "%d frames, %d boxes -> %d balls%s", tracker.frames(), tracker.boxes(),
                    tracks.size(), tracker.frames() < MIN_FRAMES
                            ? String.format(Locale.US, " (too few frames: need %d)", MIN_FRAMES) : ""));
            lines.add(String.format(Locale.US, "skipped: %d from before the look, %d stale on hub, %d wrong pipeline,"
                    + " %d blurred%s; camera latency %s", beforeLook, stale, wrongPipeline, tracker.blurred(),
                    failures > 0 ? String.format(Locale.US, ", %d read failures", failures) : "",
                    Double.isNaN(latency) ? "no result" : String.format(Locale.US, "%.0f ms", latency)));
            for (double[] t : tracks) {
                lines.add(String.format(Locale.US, "(%.1f, %.1f)  seen %d/%d  conf %.2f", t[0], t[1], (int) t[2],
                        tracker.frames(), t[3]));
            }
            return lines;
        }
    }

    /**
     * Balls ({tx, ty, hits}) from these frames: none if fewer than MIN_FRAMES were read (one or two frames cannot
     * tell a ball from a one-frame false positive), else DetectionFuser with MIN_SEEN_FRACTION of the frames.
     */
    static List<double[]> fuseFrames(List<List<double[]>> boxes) {
        if (boxes.size() < MIN_FRAMES) {
            return new ArrayList<>();
        }
        return DetectionFuser.fuse(boxes, MATCH_DEG, DetectionFuser.minHits(boxes.size(), MIN_SEEN_FRACTION));
    }

    /** What the last look saw, one line per pollen detection. */
    public List<String> lastDetections() {
        return lastDetections;
    }

    /** The last look's fused balls as {tx, ty, hits, mean confidence} degrees (calibration). */
    public List<double[]> lastAngles() {
        return lastAngles;
    }

    @Override
    public void close() {
        if (closed) {
            return;
        }
        closed = true;
        try {
            source.stop();
        } catch (RuntimeException | LinkageError ignored) {
            // Closing must never stop the OpMode-end teardown.
        }
    }

    @Override
    public String problem() {
        try {
            return closed || source.connected() ? "" : "Limelight not connected";
        } catch (RuntimeException | LinkageError e) {
            return "";
        }
    }

    private static void sleep() {
        try {
            Thread.sleep(POLL_SLEEP_MS);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
    }
}
