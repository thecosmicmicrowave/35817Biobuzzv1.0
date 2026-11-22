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

/**
 * The Limelight 3A on the chassis running a pollen detector (pipeline PIPELINE, class BALL_CLASS). look() reads up
 * to FRAMES new results (at most LOOK_TIMEOUT_MS; the robot should be still), fuses the confident pollen boxes across
 * frames in camera angles (DetectionFuser: one ball per track, tracks seen in under MIN_SEEN_FRACTION of the frames
 * dropped), then places each ball on the field with BallGeometry. Opened by autos only; a missing or failing device
 * gives a no-camera finder instead.
 */
@Configurable
public final class LimelightBallFinder implements BallFinder {

    public static String DEVICE_NAME = "limelight";
    public static int PIPELINE = 0;
    /** Hive Vision v2.0.0 labels.txt: yellow_pollen, red_nectar, blue_nectar. */
    public static String BALL_CLASS = "yellow_pollen";
    public static double MIN_CONFIDENCE = 0.5;
    public static int FRAMES = 5;
    public static double LOOK_TIMEOUT_MS = 300;
    /** Results older than this are skipped. */
    public static double MAX_STALENESS_MS = 100;
    /** A box within this many degrees of a ball's mean angle in the next frame is the same ball. */
    public static double MATCH_DEG = 2.0;
    /** A ball must show in at least this share of the frames read (0.6 of 5 = 3) or it is a false detection. */
    public static double MIN_SEEN_FRACTION = 0.6;
    /** A look that read fewer frames than this (timeout) sees no balls: too few to tell a ball from a flicker. */
    public static int MIN_FRAMES = 3;

    private static final long POLL_SLEEP_MS = 5;

    private final Limelight3A limelight;
    private boolean closed = false;
    private List<String> lastDetections = Collections.emptyList();

    private LimelightBallFinder(Limelight3A limelight) {
        this.limelight = limelight;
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
        List<FloorBall> balls = new ArrayList<>();
        List<String> lines = new ArrayList<>();
        if (closed) {
            lastDetections = lines;
            return balls;
        }
        List<List<double[]>> boxes = new ArrayList<>();
        int detections = 0;
        long deadline = System.nanoTime() + (long) (LOOK_TIMEOUT_MS * 1e6);
        double lastStamp = Double.NaN;
        int frames = 0;
        try {
            while (frames < Math.max(1, FRAMES) && System.nanoTime() < deadline
                    && !Thread.currentThread().isInterrupted()) {
                LLResult result = limelight.getLatestResult();
                if (result == null || result.getStaleness() > MAX_STALENESS_MS
                        || result.getTimestamp() == lastStamp) {
                    sleep();
                    continue;
                }
                lastStamp = result.getTimestamp();
                if (result.getPipelineIndex() != PIPELINE) {
                    // The camera fell back to another pipeline (reboot, web UI): switch back, skip this frame.
                    limelight.pipelineSwitch(PIPELINE);
                    continue;
                }
                frames++;
                List<double[]> frame = new ArrayList<>();
                boxes.add(frame);
                if (!result.isValid()) {
                    continue;
                }
                for (LLResultTypes.DetectorResult d : result.getDetectorResults()) {
                    if (!BALL_CLASS.equals(d.getClassName()) || d.getConfidence() < MIN_CONFIDENCE) {
                        continue;
                    }
                    frame.add(new double[] {d.getTargetXDegrees(), d.getTargetYDegrees()});
                    detections++;
                }
            }
        } catch (RuntimeException | LinkageError e) {
            lines.add("Limelight read failed: " + e);
        }
        List<double[]> fused = fuseFrames(boxes);
        lines.add(0, String.format(Locale.US, "%d frames, %d boxes -> %d balls%s", boxes.size(), detections,
                fused.size(), boxes.size() < MIN_FRAMES
                        ? String.format(Locale.US, " (too few frames: need %d)", MIN_FRAMES) : ""));
        for (double[] angle : fused) {
            FloorBall ball = BallGeometry.toField(angle[0], angle[1], robotPose);
            lines.add(String.format(Locale.US, "tx %.1f  ty %.1f  seen %d/%d  -> %s", angle[0], angle[1],
                    (int) angle[2], boxes.size(),
                    ball == null ? "off the floor / too far" : String.format(Locale.US, "(%.1f, %.1f)", ball.x, ball.y)));
            if (ball != null) {
                balls.add(ball);
            }
        }
        lastDetections = lines;
        return balls;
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

    @Override
    public void close() {
        if (closed) {
            return;
        }
        closed = true;
        try {
            limelight.stop();
        } catch (RuntimeException | LinkageError ignored) {
            // Closing must never stop the OpMode-end teardown.
        }
    }

    @Override
    public String problem() {
        try {
            return closed || limelight.isConnected() ? "" : "Limelight not connected";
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
