package org.firstinspires.ftc.teamcode.vision;

import android.util.Size;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * The OV9281 on the turret watching the hive tags (BIOBUZZ library, SDK 12.0). Opened by autos only. Each update()
 * hands the newest frame's tags to a TipJudge. A missing or failing camera gives a no-camera watcher instead.
 */
@Configurable
public final class HiveCamera implements HiveWatcher {

    public static String CAMERA_NAME = "turretCam";
    public static int WIDTH = 640;
    public static int HEIGHT = 480;
    /** AprilTag decimation: higher = faster, shorter range. Below 1 counts as 1. */
    public static double DECIMATION = 2;
    /** Lens intrinsics from calibration, pixels. FX or FY 0 = the SDK's built-in values for this camera, if any. */
    public static double FX = 0;
    public static double FY = 0;
    public static double CX = 0;
    public static double CY = 0;

    private final VisionPortal portal;
    private final AprilTagProcessor tags;
    private TipJudge judge;
    private List<TagReading> last = Collections.emptyList();
    private boolean closed = false;

    private HiveCamera(VisionPortal portal, AprilTagProcessor tags, Alliance alliance) {
        this.portal = portal;
        this.tags = tags;
        this.judge = new TipJudge(alliance);
    }

    /** The camera, or a no-camera watcher saying why it could not open. Never throws. */
    public static HiveWatcher open(HardwareMap hardwareMap, Alliance alliance) {
        try {
            WebcamName camera = hardwareMap.tryGet(WebcamName.class, CAMERA_NAME);
            if (camera == null) {
                return HiveWatcher.missing("no webcam named \"" + CAMERA_NAME + "\" in the robot config");
            }
            AprilTagProcessor.Builder builder = new AprilTagProcessor.Builder()
                    .setTagLibrary(AprilTagGameDatabase.getBioBuzzTagLibrary())
                    .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES);
            if (FX > 0 && FY > 0) {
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
            return new HiveCamera(portal, processor, alliance);
        } catch (RuntimeException | LinkageError e) {
            return HiveWatcher.missing("camera did not open: " + (e.getMessage() != null ? e.getMessage() : e.toString()));
        }
    }

    /** Judge for the other alliance's tag ids from now on (Hive Camera Test only). */
    public void setAlliance(Alliance alliance) {
        judge = new TipJudge(alliance);
    }

    @Override
    public void update() {
        if (closed) {
            return;
        }
        List<AprilTagDetection> fresh = tags.getFreshDetections();
        if (fresh == null) {
            return;
        }
        List<TagReading> readings = new ArrayList<>();
        for (AprilTagDetection detection : fresh) {
            if (detection instanceof AprilTagSingleDetection && detection.ftcPose != null) {
                AprilTagSingleDetection single = (AprilTagSingleDetection) detection;
                readings.add(new TagReading(single.id, detection.ftcPose.roll, detection.ftcPose.z,
                        single.decisionMargin));
            }
        }
        last = readings;
        judge.frame(readings, nowS());
    }

    @Override
    public HiveState state() {
        return judge.state(nowS());
    }

    /** The tags of the newest frame, for the test OpMode. */
    public List<TagReading> lastReadings() {
        return last;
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
            return portal.getCameraState() == VisionPortal.CameraState.ERROR ? "camera error" : "";
        } catch (RuntimeException e) {
            return "";
        }
    }

    private static double nowS() {
        return System.nanoTime() / 1e9;
    }
}
