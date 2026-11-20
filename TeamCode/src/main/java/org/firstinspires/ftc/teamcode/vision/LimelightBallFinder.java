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
 * to FRAMES new results (at most LOOK_TIMEOUT_MS; the robot should be still), places every confident pollen on the
 * field with BallGeometry and merges repeats. Opened by autos only; a missing or failing device gives a no-camera
 * finder instead.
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
                if (!result.isValid()) {
                    continue;
                }
                for (LLResultTypes.DetectorResult d : result.getDetectorResults()) {
                    if (!BALL_CLASS.equals(d.getClassName()) || d.getConfidence() < MIN_CONFIDENCE) {
                        continue;
                    }
                    FloorBall ball = BallGeometry.toField(d.getTargetXDegrees(), d.getTargetYDegrees(), robotPose);
                    lines.add(String.format(Locale.US, "tx %.1f  ty %.1f  conf %.2f  -> %s", d.getTargetXDegrees(),
                            d.getTargetYDegrees(), d.getConfidence(), ball == null ? "off the floor / too far"
                                    : String.format(Locale.US, "(%.1f, %.1f)", ball.x, ball.y)));
                    if (ball != null) {
                        balls.add(ball);
                    }
                }
            }
        } catch (RuntimeException | LinkageError e) {
            lines.add("Limelight read failed: " + e);
        }
        lastDetections = lines;
        return BallPicker.merge(balls);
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
