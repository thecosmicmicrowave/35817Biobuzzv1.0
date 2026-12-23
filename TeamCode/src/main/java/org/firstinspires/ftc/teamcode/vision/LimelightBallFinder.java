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
 * <p>
 * Nectar (RED_NECTAR_CLASS, BLUE_NECTAR_CLASS) goes through the same steps on its own (its own fuse / tracker, so a
 * pollen and a nectar never merge), placed with BallGeometry.NECTAR_RADIUS_IN, and comes out as nectar() on a look or
 * a watch: obstacles for the planner, never balls to take.
 */
@Configurable
public final class LimelightBallFinder implements BallFinder {

    public static String DEVICE_NAME = "limelight";
    public static int PIPELINE = 0;
    /**
     * Teleop parks the Limelight on this pipeline (set it up in the Limelight web page as the lightest one: lowest
     * resolution and frame rate, no detector) so it does less work while nobody reads it. Autos switch back to
     * PIPELINE when they open it. -1 = leave the Limelight alone.
     */
    public static int IDLE_PIPELINE = 9;
    /** Hive Vision v2.0.0 labels.txt: yellow_pollen, red_nectar, blue_nectar. */
    public static String BALL_CLASS = "yellow_pollen";
    /**
     * Nectar classes (either colour jams the intake): kept apart from pollen as obstacles the planner stays clear of,
     * placed with BallGeometry.NECTAR_RADIUS_IN. Same MIN_CONFIDENCE as pollen.
     */
    public static String RED_NECTAR_CLASS = "red_nectar";
    public static String BLUE_NECTAR_CLASS = "blue_nectar";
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

        /** The box's angular width, degrees (NaN if unknown). */
        final double widthDeg;
        /** The box's angular height, degrees (NaN if unknown). */
        final double heightDeg;

        Detection(String className, double tx, double ty, double confidence) {
            this(className, tx, ty, confidence, Double.NaN, Double.NaN);
        }

        Detection(String className, double tx, double ty, double confidence, double widthDeg) {
            this(className, tx, ty, confidence, widthDeg, Double.NaN);
        }

        Detection(String className, double tx, double ty, double confidence, double widthDeg, double heightDeg) {
            this.className = className;
            this.tx = tx;
            this.ty = ty;
            this.confidence = confidence;
            this.widthDeg = widthDeg;
            this.heightDeg = heightDeg;
        }
    }

    /** The Limelight 3A's horizontal field of view, degrees. */
    public static double HFOV_DEG = 54.5;
    /** The detector pipeline's image width, pixels (the box corners come in pixels; LLResult does not report it). */
    public static double IMAGE_WIDTH_PX = 640;
    /**
     * A box wider than this many times one ball's expected angular width at its range is two touching balls side by
     * side (the detector drew one box round both).
     */
    public static double WIDE_BOX_FACTOR = 1.6;
    /** The Limelight 3A's vertical field of view, degrees. */
    public static double VFOV_DEG = 42;
    /** The detector pipeline's image height, pixels (LLResult does not report it). */
    public static double IMAGE_HEIGHT_PX = 480;
    /**
     * A box taller than this many times one ball's expected angular size at its range is two balls, one behind the
     * other along the line of sight.
     */
    public static double TALL_BOX_FACTOR = 1.6;
    /**
     * A box whose width ratio x height ratio (each against one ball's expected angular size) reaches this is two
     * balls: a pair touching at an angle is only moderately wider AND taller than one ball.
     */
    public static double AREA_FACTOR = 1.8;
    /**
     * A box shorter than this many times one ball's expected angular height is a ball with its lower part hidden (behind
     * a flower, a rail, another robot's bumper): its centre then sits too high and reads too far away, so the ball is
     * placed from the box's top edge instead (unoccludedTy). 0 = off.
     */
    public static double OCCLUDED_HEIGHT_FACTOR = 0;

    /** split() output, index 5: one ball; split because wide (rw at least WIDE_BOX_FACTOR); split by tall/area. */
    static final int ONE = 0;
    static final int WIDE = 1;
    static final int TALL_OR_AREA = 2;

    /**
     * The angular width (degrees) of a detector box from its corner points in pixels (DetectorResult
     * getTargetCorners, [x, y] each): the leftmost and rightmost x through a pinhole lens of HFOV_DEG over
     * IMAGE_WIDTH_PX. NaN with no corners.
     */
    static double boxWidthDeg(List<List<Double>> corners) {
        return boxSpanDeg(corners, 0, IMAGE_WIDTH_PX, HFOV_DEG);
    }

    /** The angular height (degrees) of a detector box: as boxWidthDeg, on y over IMAGE_HEIGHT_PX and VFOV_DEG. */
    static double boxHeightDeg(List<List<Double>> corners) {
        return boxSpanDeg(corners, 1, IMAGE_HEIGHT_PX, VFOV_DEG);
    }

    /** The angle between the lowest and highest corner coordinate [axis] through a pinhole lens; NaN if unknown. */
    private static double boxSpanDeg(List<List<Double>> corners, int axis, double imagePx, double fovDeg) {
        if (corners == null || corners.isEmpty()) {
            return Double.NaN;
        }
        double lo = Double.MAX_VALUE;
        double hi = -Double.MAX_VALUE;
        for (List<Double> c : corners) {
            if (c == null || c.size() <= axis || c.get(axis) == null) {
                return Double.NaN;
            }
            lo = Math.min(lo, c.get(axis));
            hi = Math.max(hi, c.get(axis));
        }
        double half = imagePx / 2;
        double f = half / Math.tan(Math.toRadians(fovDeg / 2));
        return Math.toDegrees(Math.atan((hi - half) / f) - Math.atan((lo - half) / f));
    }

    /**
     * The angle (degrees) one ball spans seen at (tx, ty): 2 asin(BALL_RADIUS_IN / d), d the 3-D distance from the
     * lens to the ball centre placed at the box centre by BallGeometry. A sphere looks round, so this is the expected
     * width and height. NaN when the box centre is not on the floor in range.
     */
    static double oneBallDeg(double tx, double ty) {
        return oneBallDeg(tx, ty, BallGeometry.BALL_RADIUS_IN);
    }

    /** oneBallDeg for a ball of this radius, inches (nectar: BallGeometry.NECTAR_RADIUS_IN). */
    static double oneBallDeg(double tx, double ty, double radiusIn) {
        FloorBall b = BallGeometry.toField(tx, ty, new Pose(0, 0, 0), radiusIn);
        if (b == null) {
            return Double.NaN;
        }
        double ground = Math.hypot(b.x - BallGeometry.CAM_FORWARD_IN, b.y - BallGeometry.CAM_LEFT_IN);
        double d = Math.hypot(ground, BallGeometry.CAM_HEIGHT_IN - radiusIn);
        return 2 * Math.toDegrees(Math.asin(Math.min(1, radiusIn / d)));
    }

    /** True for a nectar class (RED_NECTAR_CLASS or BLUE_NECTAR_CLASS). */
    static boolean isNectar(String className) {
        return RED_NECTAR_CLASS.equals(className) || BLUE_NECTAR_CLASS.equals(className);
    }

    /** {rw, rh}: the box's width and height over one ball's expected angle at its range (NaN where unknown). */
    static double[] boxRatios(double tx, double ty, double widthDeg, double heightDeg) {
        return ratios(widthDeg, heightDeg, oneBallDeg(tx, ty));
    }

    private static double[] ratios(double widthDeg, double heightDeg, double one) {
        return new double[] {widthDeg / one, heightDeg / one};
    }

    /**
     * The ball centre's ty (degrees) for a box of this height: ty itself, unless the box is shorter than
     * OCCLUDED_HEIGHT_FACTOR x one ball's angle (the bottom hidden). Then the top edge (ty + heightDeg / 2) is taken
     * as the ball's top and the centre put one ball radius (angular, at the range that gives) below it.
     */
    static double unoccludedTy(double tx, double ty, double heightDeg, double radiusIn) {
        if (!(OCCLUDED_HEIGHT_FACTOR > 0) || Double.isNaN(heightDeg) || heightDeg <= 0) {
            return ty;
        }
        double one = oneBallDeg(tx, ty, radiusIn);
        if (Double.isNaN(one) || heightDeg >= OCCLUDED_HEIGHT_FACTOR * one) {
            return ty;
        }
        double top = ty + heightDeg / 2;
        double centre = ty;
        for (int i = 0; i < 8; i++) {
            double size = oneBallDeg(tx, centre, radiusIn);
            if (Double.isNaN(size)) {
                return ty;
            }
            centre = top - size / 2;
        }
        return centre;
    }

    /** One detector box with a known width only (height unknown): see the full split(). */
    static List<double[]> split(double tx, double ty, double confidence, double widthDeg) {
        return split(tx, ty, confidence, widthDeg, Double.NaN);
    }

    /**
     * One detector box as tracker input, each {tx, ty, confidence, rw, rh, kind}: rw, rh the box's ratios (boxRatios;
     * both halves of a split box carry the whole box's), kind ONE, WIDE or TALL_OR_AREA.
     * <ul>
     * <li>Two balls if rw &gt;= WIDE_BOX_FACTOR, or rh &gt;= TALL_BOX_FACTOR, or rw x rh &gt;= AREA_FACTOR (kind WIDE
     *     whenever rw &gt;= WIDE_BOX_FACTOR, else TALL_OR_AREA). Never more than two.</li>
     * <li>The two centres go along the axis with the bigger excess, each half a ball in from its box edge (one = the
     *     expected single-ball angle at the box centre): rw &gt;= rh (or no height) -&gt; side by side at
     *     tx -/+ (width - one) / 2, same ty; else one behind the other at ty -/+ (height - one) / 2, same tx. For a
     *     box two balls wide that is width / 4 (Fix 7); one behind the other it is the true gap, about one ball
     *     apart on the floor (the far ball shows only a sliver above the near one, so the box is barely taller). A
     *     pair touching at an angle (diagonal) cannot be told from its box: it is placed on that one axis.</li>
     * <li>If one half would be off the floor or past MAX_RANGE_IN only because of the offset, both halves take the
     *     other half's position: the count is kept, the position is the one that is on the floor.</li>
     * <li>A box of unknown size, or off the floor, is one ball (ratios NaN where unknown).</li>
     * </ul>
     */
    static List<double[]> split(double tx, double ty, double confidence, double widthDeg, double heightDeg) {
        return split(tx, ty, confidence, widthDeg, heightDeg, BallGeometry.BALL_RADIUS_IN);
    }

    /**
     * split() for balls of this radius, inches (nectar: BallGeometry.NECTAR_RADIUS_IN): the box is measured against
     * one such ball's angle, and a half is "on the floor" with its centre that high.
     */
    static List<double[]> split(double tx, double ty, double confidence, double widthDeg, double heightDeg,
                                double radiusIn) {
        ty = unoccludedTy(tx, ty, heightDeg, radiusIn);
        double one = oneBallDeg(tx, ty, radiusIn);
        double[] r = ratios(widthDeg, heightDeg, one);
        double rw = r[0];
        double rh = r[1];
        boolean wide = rw >= WIDE_BOX_FACTOR;
        boolean tall = rh >= TALL_BOX_FACTOR;
        boolean area = rw * rh >= AREA_FACTOR;
        List<double[]> out = new ArrayList<>();
        if (wide || tall || area) {
            int kind = wide ? WIDE : TALL_OR_AREA;
            boolean vertical = Double.isNaN(rw) || rh > rw;
            double[] a;
            double[] b;
            if (vertical) {
                double off = (heightDeg - one) / 2;
                a = new double[] {tx, ty - off};
                b = new double[] {tx, ty + off};
            } else {
                double off = (widthDeg - one) / 2;
                a = new double[] {tx - off, ty};
                b = new double[] {tx + off, ty};
            }
            boolean aOn = BallGeometry.toField(a[0], a[1], new Pose(0, 0, 0), radiusIn) != null;
            boolean bOn = BallGeometry.toField(b[0], b[1], new Pose(0, 0, 0), radiusIn) != null;
            if (aOn && !bOn) {
                b = a;
            } else if (bOn && !aOn) {
                a = b;
            }
            out.add(new double[] {a[0], a[1], confidence, rw, rh, kind});
            out.add(new double[] {b[0], b[1], confidence, rw, rh, kind});
            return out;
        }
        out.add(new double[] {tx, ty, confidence, rw, rh, ONE});
        return out;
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
                                d.getConfidence(), boxWidthDeg(d.getTargetCorners()),
                                boxHeightDeg(d.getTargetCorners())));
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

    /** Switch the Limelight to IDLE_PIPELINE without reading it (teleop). Does nothing if missing. Never throws. */
    public static void idle(HardwareMap hardwareMap) {
        if (IDLE_PIPELINE < 0) {
            return;
        }
        try {
            Limelight3A limelight = hardwareMap.tryGet(Limelight3A.class, DEVICE_NAME);
            if (limelight != null) {
                limelight.pipelineSwitch(IDLE_PIPELINE);
            }
        } catch (RuntimeException | LinkageError e) {
            // No Limelight answering: nothing to idle.
        }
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
        /** Nectar boxes, one list per frame read (as boxes: the frame count sets the hits a nectar needs). */
        private final List<List<double[]>> nectarBoxes = new ArrayList<>();
        private List<FloorBall> nectar = Collections.emptyList();
        private int nectarDetections;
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
                List<double[]> nectarFrame = new ArrayList<>();
                nectarBoxes.add(nectarFrame);
                if (f.valid) {
                    for (Detection d : f.detections) {
                        if (d.confidence < MIN_CONFIDENCE) {
                            continue;
                        }
                        if (isNectar(d.className)) {
                            nectarFrame.addAll(split(d.tx, d.ty, d.confidence, d.widthDeg, d.heightDeg,
                                    BallGeometry.NECTAR_RADIUS_IN));
                            nectarDetections++;
                            continue;
                        }
                        if (!BALL_CLASS.equals(d.className)) {
                            continue;
                        }
                        // A box two balls wide, tall or big is two balls (see split()), here too.
                        frame.addAll(split(d.tx, d.ty, d.confidence, d.widthDeg, d.heightDeg));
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
                lines.add(String.format(Locale.US, "tx %.1f  ty %.1f  seen %d/%d  conf %.2f  %s  -> %s", angle[0],
                        angle[1], (int) angle[2], boxes.size(), angle[3], ratios(angle), where));
                if (ball != null) {
                    balls.add(ball);
                }
            }
            lines.add(1, farthest < 0 ? "farthest ball: none" : String.format(Locale.US, "farthest ball: %.0f in",
                    farthest));
            // Nectar: fused on its own (never with a pollen), placed with the nectar radius; listed after the pollen.
            List<FloorBall> seenNectar = new ArrayList<>();
            List<double[]> fusedNectar = fuseFrames(nectarBoxes);
            for (double[] angle : fusedNectar) {
                FloorBall n = BallGeometry.toField(angle[0], angle[1], robotPose, BallGeometry.NECTAR_RADIUS_IN);
                if (n != null) {
                    seenNectar.add(n);
                }
            }
            if (nectarDetections > 0) {
                lines.add(String.format(Locale.US, "nectar: %d boxes -> %d", nectarDetections, seenNectar.size()));
                for (FloorBall n : seenNectar) {
                    lines.add(String.format(Locale.US, "nectar (%.1f, %.1f)", n.x, n.y));
                }
            }
            nectar = seenNectar;
            lastDetections = lines;
            result = balls;
            return result;
        }

        @Override
        public List<FloorBall> nectar() {
            return nectar;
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
        /** Nectar, tracked apart (fed every accepted frame, like tracker, so their frame counts agree). */
        private final BallTracker nectarTracker;
        private final long began;
        private double lastStamp = Double.NaN;
        private int stale;
        private int beforeLook;
        private int wrongPipeline;
        private int failures;
        private int wide;
        private int tallOrArea;
        private double latency = Double.NaN;

        LimelightWatch(PoseHistory history) {
            began = clock.getAsLong();
            tracker = new BallTracker(history, began);
            nectarTracker = new BallTracker(history, began, BallGeometry.NECTAR_RADIUS_IN);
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
                List<double[]> nectarBoxes = new ArrayList<>();
                if (f.valid) {
                    for (Detection d : f.detections) {
                        if (isNectar(d.className) && d.confidence >= MIN_CONFIDENCE) {
                            nectarBoxes.addAll(split(d.tx, d.ty, d.confidence, d.widthDeg, d.heightDeg,
                                    BallGeometry.NECTAR_RADIUS_IN));
                        } else if (BALL_CLASS.equals(d.className) && d.confidence >= MIN_CONFIDENCE) {
                            List<double[]> balls = split(d.tx, d.ty, d.confidence, d.widthDeg, d.heightDeg);
                            if (balls.size() > 1) {
                                if (balls.get(0)[5] == WIDE) {
                                    wide++;
                                } else {
                                    tallOrArea++;
                                }
                            }
                            boxes.addAll(balls);
                        }
                    }
                }
                if (tracker.addFrame(capture, boxes) == BallTracker.TOO_OLD) {
                    beforeLook++;
                }
                nectarTracker.addFrame(capture, nectarBoxes);
            } catch (RuntimeException | LinkageError e) {
                failures++;
            }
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
            List<double[]> tracks = tracker.tracks();
            lines.add(String.format(Locale.US, "%d frames, %d boxes -> %d balls%s", tracker.frames(), tracker.boxes(),
                    tracks.size(), tracker.frames() < MIN_FRAMES
                            ? String.format(Locale.US, " (too few frames: need %d)", MIN_FRAMES) : ""));
            lines.add(String.format(Locale.US, "skipped: %d from before the look, %d stale on hub, %d wrong pipeline,"
                    + " %d blurred%s%s%s%s; camera latency %s", beforeLook, stale, wrongPipeline, tracker.blurred(),
                    failures > 0 ? String.format(Locale.US, ", %d read failures", failures) : "",
                    wide > 0 ? String.format(Locale.US, "; wide box -> 2: %d", wide) : "",
                    tallOrArea > 0 ? String.format(Locale.US, "; tall/area box -> 2: %d", tallOrArea) : "",
                    tracker.splits() > 0 ? String.format(Locale.US, "; merged track split: %d", tracker.splits()) : "",
                    Double.isNaN(latency) ? "no result" : String.format(Locale.US, "%.0f ms", latency)));
            for (double[] t : tracks) {
                lines.add(String.format(Locale.US, "(%.1f, %.1f)  seen %d/%d  conf %.2f  %s", t[0], t[1], (int) t[2],
                        tracker.frames(), t[3], ratios(t)));
            }
            if (nectarTracker.boxes() > 0) {
                List<double[]> nectar = nectarTracker.tracks();
                lines.add(String.format(Locale.US, "nectar: %d boxes -> %d", nectarTracker.boxes(), nectar.size()));
                for (double[] t : nectar) {
                    lines.add(String.format(Locale.US, "nectar (%.1f, %.1f)  seen %d/%d  conf %.2f", t[0], t[1],
                            (int) t[2], nectarTracker.frames(), t[3]));
                }
            }
            return lines;
        }
    }

    /**
     * "box rw x rh" from a fused ball {.., .., hits, confidence, rw, rh}: its boxes' mean width and height over one
     * ball's expected angle (about 1 x 1 for a lone ball; read it on the robot to tune the split factors). "box ?"
     * when unknown.
     */
    private static String ratios(double[] ball) {
        if (ball.length < 6 || !Double.isFinite(ball[4]) || !Double.isFinite(ball[5])) {
            return "box ?";
        }
        return String.format(Locale.US, "box %.2f x %.2f", ball[4], ball[5]);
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
