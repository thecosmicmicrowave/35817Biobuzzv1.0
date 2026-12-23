package org.firstinspires.ftc.teamcode.vision;

import android.util.Size;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.matrices.MatrixF;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.stream.CameraStreamSource;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.HiveCell;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.TimeUnit;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * The OV9281 on the turret watching the hive tags (BIOBUZZ library, SDK 12.0). Opened by autos only. Each update()
 * places the newest frame's tags in the world (HiveGeometry, from the robot pose and turret angle given at open())
 * and hands them to a TipJudge. A missing or failing camera gives a no-camera watcher instead.
 */
@Configurable
public final class HiveCamera implements HiveWatcher {

    public static String CAMERA_NAME = "turretCam";
    public static int WIDTH = 640;
    public static int HEIGHT = 480;
    /** AprilTag decimation: higher = faster, shorter range. Below 1 counts as 1. 1: the hive tags are small and far. */
    public static double DECIMATION = 1;
    /**
     * Lens intrinsics, pixels, at WIDTH x HEIGHT. The defaults are a GUESS (focal 500, center of a 640x480 image) so
     * the pose math is defined; replace them with tools/calibrate_ov9281.py results, or use the Hive Camera Test's
     * distance helper for FX/FY. FX or FY 0 = the SDK's built-in values for this camera, if any. Read at open().
     */
    public static double FX = 525.8; // calibrated on the robot 2026-11-23 (tag at 48 in read 47.9)
    public static double FY = 525.8;
    public static double CX = 320;
    public static double CY = 240;
    /** Fixed exposure and gain instead of auto: auto blurs the tags against the ceiling lights. */
    public static boolean MANUAL_EXPOSURE = true;
    /** Manual exposure, milliseconds (clamped to what the camera supports). */
    public static long EXPOSURE_MS = 1;
    /** Manual gain (clamped to what the camera supports). */
    public static int GAIN = 250;
    /** The window for the per-cell "seen" fraction and the detection rate, seconds. */
    public static double SEEN_WINDOW_S = 2;

    private final VisionPortal portal;
    private final AprilTagProcessor tags;
    private Alliance alliance;
    private TipJudge judge;
    private final ArrayDeque<double[]> frames = new ArrayDeque<>();
    private boolean controlsTried = false;
    private long appliedExposureMs = -1;
    private int appliedGain = -1;
    private boolean appliedManual = false;
    private String controlsStatus = "waiting for the camera to stream";
    private String controlsProblem = "";
    private List<TagReading> last = Collections.emptyList();
    private boolean closed = false;
    private final Supplier<Pose> robotPose;
    private final DoubleSupplier turretDeg;
    private final double openedFx;
    private final double openedFy;
    private double lastHeadingRad = Double.NaN;
    private double lastTurretDeg = Double.NaN;
    private double lastRobotX = Double.NaN;
    private double lastRobotY = Double.NaN;
    private final Supplier<HiveCell> facingCell;
    private final BooleanSupplier aimed;
    private HiveCell lastFacing;
    private boolean lastAimed;

    private HiveCamera(VisionPortal portal, AprilTagProcessor tags, Alliance alliance, Supplier<Pose> robotPose,
            DoubleSupplier turretDeg, Supplier<HiveCell> facingCell, BooleanSupplier aimed, double openedFx,
            double openedFy) {
        this.portal = portal;
        this.tags = tags;
        this.alliance = alliance;
        this.judge = new TipJudge(alliance);
        this.robotPose = robotPose;
        this.turretDeg = turretDeg;
        this.facingCell = facingCell;
        this.aimed = aimed;
        this.openedFx = openedFx;
        this.openedFy = openedFy;
    }

    /** Without a facing cell the visibility judge cannot decide: always UNKNOWN. Prefer the full open(). */
    public static HiveWatcher open(HardwareMap hardwareMap, Alliance alliance) {
        return open(hardwareMap, alliance, null, null, null, null);
    }

    /**
     * The camera, or a no-camera watcher saying why it could not open. Never throws. Read every update(), any may be
     * null: robotPose (Pedro pose; telemetry x, y only) and turretDeg (Turret angle; telemetry x, y only); facingCell =
     * the cell on the robot's side of the hive, which the turret aims at (null supplier or value = UNKNOWN); aimed =
     * the turret is on its target, so the frame counts (null supplier = always counts).
     */
    public static HiveWatcher open(HardwareMap hardwareMap, Alliance alliance, Supplier<Pose> robotPose,
            DoubleSupplier turretDeg, Supplier<HiveCell> facingCell, BooleanSupplier aimed) {
        try {
            WebcamName camera = hardwareMap.tryGet(WebcamName.class, CAMERA_NAME);
            if (camera == null) {
                return HiveWatcher.missing("no webcam named \"" + CAMERA_NAME + "\" in the robot config");
            }
            AprilTagProcessor.Builder builder = new AprilTagProcessor.Builder()
                    .setTagLibrary(AprilTagGameDatabase.getBioBuzzTagLibrary())
                    .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES);
            boolean intrinsics = FX > 0 && FY > 0;
            if (intrinsics) {
                builder.setLensIntrinsics(FX, FY, CX, CY);
            }
            AprilTagProcessor processor = builder.build();
            processor.setDecimation((float) Math.max(1, DECIMATION));
            VisionPortal portal = new VisionPortal.Builder()
                    .setCamera(camera)
                    .setCameraResolution(new Size(WIDTH, HEIGHT))
                    // The OV9281 gives 640x480 only as MJPEG (120 fps); YUY2 (the default) is 1280x800/720 at 10 fps.
                    .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                    .enableLiveView(false)
                    .addProcessor(processor)
                    .build();
            return new HiveCamera(portal, processor, alliance, robotPose, turretDeg, facingCell, aimed,
                    intrinsics ? FX : Double.NaN, intrinsics ? FY : Double.NaN);
        } catch (RuntimeException | LinkageError e) {
            return HiveWatcher.missing("camera did not open: " + (e.getMessage() != null ? e.getMessage() : e.toString()));
        }
    }

    /** Judge for the other alliance's tag ids from now on (Hive Camera Test only). */
    public void setAlliance(Alliance alliance) {
        this.alliance = alliance;
        judge = new TipJudge(alliance);
    }

    @Override
    public void update() {
        if (closed) {
            return;
        }
        applyControls();
        List<AprilTagDetection> fresh = tags.getFreshDetections();
        if (fresh == null) {
            return;
        }
        readMount();
        List<TagReading> readings = new ArrayList<>();
        for (AprilTagDetection detection : fresh) {
            if (detection.ftcPose == null || detection.rawPose == null || detection.rawPose.R == null) {
                continue;
            }
            TagReading reading = null;
            if (detection instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection single = (AprilTagSingleDetection) detection;
                reading = reading(single.id, detection, null, single.decisionMargin);
            } else if (detection instanceof AprilTagClusterDetection) {
                // The BIOBUZZ library groups each cell's four tags into a cluster, and the processor reports the
                // cluster as one detection (one pose for the whole cell) instead of the member tags.
                AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
                int id = clusterTagId(cluster.metadata == null ? null : cluster.metadata.name);
                if (id >= 0) {
                    reading = reading(id, detection, HiveGeometry.TAG_ROW_CENTER, cluster.percentClusterFound);
                }
            }
            if (reading != null) {
                readings.add(HiveGeometry.locate(reading, lastRobotX, lastRobotY, lastHeadingRad, lastTurretDeg));
            }
        }
        last = readings;
        double now = nowS();
        recordFrame(readings, now);
        lastFacing = null;
        lastAimed = true;
        try {
            lastFacing = facingCell == null ? null : facingCell.get();
            lastAimed = aimed == null || aimed.getAsBoolean();
        } catch (RuntimeException ignored) {
            // no facing cell this frame: UNKNOWN
        }
        judge.frame(readings, lastFacing, lastAimed, streaming(), now);
    }

    /** True while the camera reports STREAMING (false when closed or on any error). */
    public boolean streaming() {
        if (closed) {
            return false;
        }
        try {
            return portal.getCameraState() == VisionPortal.CameraState.STREAMING;
        } catch (RuntimeException | LinkageError e) {
            return false;
        }
    }

    /** The facing cell the newest frame was judged for (null = none). */
    public HiveCell facing() {
        return lastFacing;
    }

    /** Whether the newest frame counted (turret on target). */
    public boolean lastFrameAimed() {
        return lastAimed;
    }

    /** Counting frames in the judge's window now. */
    public int framesInWindow() {
        return judge.framesInWindow(nowS());
    }

    /** Window frames that saw the facing cell. */
    public int facingSeenInWindow() {
        return judge.facingSeenInWindow(nowS());
    }

    /** Window frames that saw the other cell. */
    public int otherSeenInWindow() {
        return judge.otherSeenInWindow(nowS());
    }

    /** Why the judge says what it says. */
    public String reason() {
        return judge.reason(nowS());
    }

    /** What the window says right now (state() is the latched last decision). */
    public HiveState currentState() {
        return judge.current(nowS());
    }

    /** Seconds since the last decision (NaN before the first). */
    public double decisionAgeS() {
        return nowS() - judge.lastDecisionS();
    }

    /** A cell's mean signed elevation in the window, degrees (NaN if not seen). */
    public double signedElevation(HiveCell cell) {
        return judge.signedElevation(cell, nowS());
    }

    /** A cell's vote: itself up, the other cell up, or null (not seen enough). */
    public HiveCell vote(HiveCell cell) {
        return judge.vote(cell, nowS());
    }

    /** Window frames that saw this cell. */
    public int seenInWindow(HiveCell cell) {
        return judge.seenInWindow(cell, nowS());
    }

    @Override
    public long decisionCount() {
        return judge.decisionCount();
    }

    /** From rawPose (OpenCV camera axes, row-major R; inches because the processor's output unit is INCH). */
    private static TagReading reading(int id, AprilTagDetection detection, double[] centerInObject, double quality) {
        MatrixF matrix = detection.rawPose.R;
        double[] r = new double[9];
        for (int row = 0; row < 3; row++) {
            for (int col = 0; col < 3; col++) {
                r[row * 3 + col] = matrix.get(row, col);
            }
        }
        return TagReading.fromRawPose(id, detection.rawPose.x, detection.rawPose.y, detection.rawPose.z, r,
                centerInObject, detection.ftcPose.roll, detection.ftcPose.pitch, detection.ftcPose.yaw, quality);
    }

    /** The robot pose and turret angle for this frame; NaN for whatever is missing or failing. */
    private void readMount() {
        lastRobotX = Double.NaN;
        lastRobotY = Double.NaN;
        lastHeadingRad = Double.NaN;
        lastTurretDeg = Double.NaN;
        try {
            Pose pose = robotPose == null ? null : robotPose.get();
            if (pose != null) {
                lastRobotX = pose.x();
                lastRobotY = pose.y();
                lastHeadingRad = pose.heading();
            }
            if (turretDeg != null) {
                lastTurretDeg = turretDeg.getAsDouble();
            }
        } catch (RuntimeException ignored) {
            // no pose this frame: heights still work, tilt reads unknown
        }
    }

    /** The robot pose and turret angle the newest frame was placed with: x, y (in), heading (rad), turret (deg). */
    public double[] lastMount() {
        return new double[] {lastRobotX, lastRobotY, lastHeadingRad, lastTurretDeg};
    }

    /** The FX the open camera uses (NaN = the SDK's own intrinsics); FX/FY edits apply at the next open(). */
    public double openedFx() {
        return openedFx;
    }

    /** The FY the open camera uses (NaN = the SDK's own intrinsics). */
    public double openedFy() {
        return openedFy;
    }

    /** The alliance whose tag ids are judged. */
    public Alliance alliance() {
        return alliance;
    }

    private void recordFrame(List<TagReading> readings, double now) {
        boolean a = false;
        boolean b = false;
        for (TagReading tag : readings) {
            HiveCell cell = TipJudge.cellOf(alliance, tag.id);
            a |= cell == HiveCell.A;
            b |= cell == HiveCell.B;
        }
        frames.addLast(new double[] {now, a ? 1 : 0, b ? 1 : 0});
        trim(now);
    }

    private void trim(double now) {
        while (!frames.isEmpty() && now - frames.peekFirst()[0] > SEEN_WINDOW_S) {
            frames.removeFirst();
        }
    }

    /** Fraction (0-1) of the camera frames in the last SEEN_WINDOW_S seconds that had this cell; 0 with no frames. */
    public double seenFraction(HiveCell cell) {
        trim(nowS());
        if (frames.isEmpty()) {
            return 0;
        }
        int index = cell == HiveCell.A ? 1 : 2;
        int seen = 0;
        for (double[] frame : frames) {
            seen += frame[index] > 0 ? 1 : 0;
        }
        return seen / (double) frames.size();
    }

    /** Camera frames handed to update() per second over the last SEEN_WINDOW_S seconds (the detector's rate). */
    public double detectionFps() {
        trim(nowS());
        return frames.size() / Math.max(0.1, SEEN_WINDOW_S);
    }


    /**
     * Once the camera is STREAMING (and again whenever MANUAL_EXPOSURE, EXPOSURE_MS or GAIN change), sets manual
     * exposure and gain. Never throws; a failure is reported by problem() and retried only after a config change.
     */
    private void applyControls() {
        try {
            if (portal.getCameraState() != VisionPortal.CameraState.STREAMING) {
                return;
            }
            boolean unchanged = controlsTried && appliedManual == MANUAL_EXPOSURE
                    && appliedExposureMs == EXPOSURE_MS && appliedGain == GAIN;
            if (unchanged) {
                return;
            }
            controlsTried = true;
            appliedManual = MANUAL_EXPOSURE;
            appliedExposureMs = EXPOSURE_MS;
            appliedGain = GAIN;
            controlsProblem = "";
            ExposureControl exposure = portal.getCameraControl(ExposureControl.class);
            GainControl gain = portal.getCameraControl(GainControl.class);
            String ranges = "";
            if (exposure != null) {
                ranges = String.format(Locale.US, "exposure range %d-%d ms",
                        exposure.getMinExposure(TimeUnit.MILLISECONDS), exposure.getMaxExposure(TimeUnit.MILLISECONDS));
            }
            if (gain != null) {
                ranges += String.format(Locale.US, "%sgain range %d-%d", ranges.isEmpty() ? "" : ", ",
                        gain.getMinGain(), gain.getMaxGain());
            }
            if (!MANUAL_EXPOSURE) {
                controlsStatus = "auto exposure; " + ranges;
                return;
            }
            String applied = "";
            String failed = "";
            if (exposure == null) {
                failed = "no exposure control";
            } else if (!exposure.isModeSupported(ExposureControl.Mode.Manual)
                    || !exposure.setMode(ExposureControl.Mode.Manual)) {
                failed = "manual exposure mode refused";
            } else {
                long ms = Math.max(EXPOSURE_MS, exposure.getMinExposure(TimeUnit.MILLISECONDS));
                long max = exposure.getMaxExposure(TimeUnit.MILLISECONDS);
                if (max > 0) {
                    ms = Math.min(ms, max);
                }
                if (exposure.setExposure(ms, TimeUnit.MILLISECONDS)) {
                    applied = "manual exposure " + ms + " ms";
                } else {
                    failed = "exposure " + ms + " ms refused";
                }
            }
            if (gain == null) {
                failed += (failed.isEmpty() ? "" : "; ") + "no gain control";
            } else {
                int g = Math.max(gain.getMinGain(), Math.min(gain.getMaxGain(), GAIN));
                if (gain.setGain(g)) {
                    applied += (applied.isEmpty() ? "" : ", ") + "gain " + g;
                } else {
                    failed += (failed.isEmpty() ? "" : "; ") + "gain " + g + " refused";
                }
            }
            controlsStatus = applied + (applied.isEmpty() ? "" : "; ") + ranges;
            if (!failed.isEmpty()) {
                controlsProblem = "exposure/gain not fully applied: " + failed;
            }
        } catch (RuntimeException | LinkageError e) {
            controlsProblem = "exposure/gain failed: " + (e.getMessage() != null ? e.getMessage() : e.toString());
        }
    }

    /** What was applied and the camera's exposure and gain ranges, for telemetry. */
    public String controlsStatus() {
        return controlsProblem.isEmpty() ? controlsStatus : controlsStatus + " (" + controlsProblem + ")";
    }

    @Override
    public HiveState state() {
        return judge.state(nowS());
    }

    /** The tags of the newest frame, for the test OpMode. */
    public List<TagReading> lastReadings() {
        return last;
    }

    /** The camera feed, for streaming to Panels (test OpMode only). */
    public CameraStreamSource streamSource() {
        return portal;
    }

    /**
     * A member tag id standing for a BIOBUZZ cluster (so TipJudge maps it to its cell like a single tag), or -1:
     * RED SCORING 30-33, RED AUDIENCE 34-37, BLUE AUDIENCE 38-41, BLUE SCORING 42-45 (SDK 12.0 AprilTagGameDatabase).
     */
    static int clusterTagId(String name) {
        if ("RED SCORING".equals(name)) {
            return 30;
        } else if ("RED AUDIENCE".equals(name)) {
            return 34;
        } else if ("BLUE AUDIENCE".equals(name)) {
            return 38;
        } else if ("BLUE SCORING".equals(name)) {
            return 42;
        }
        return -1;
    }

    /** Camera frames per second. */
    public double fps() {
        return closed ? 0 : portal.getFps();
    }

    @Override
    public void close() {
        if (!closed) {
            closed = true;
            try {
                portal.close();
            } catch (RuntimeException | LinkageError ignored) {
                // a failing close must never stop the OpMode-end teardown
            }
        }
    }

    @Override
    public String problem() {
        if (closed) {
            return "";
        }
        try {
            if (portal.getCameraState() == VisionPortal.CameraState.ERROR) {
                return "camera error";
            }
            return controlsProblem;
        } catch (RuntimeException e) {
            return controlsProblem;
        }
    }

    private static double nowS() {
        return System.nanoTime() / 1e9;
    }
}
