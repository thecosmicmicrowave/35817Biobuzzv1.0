package org.firstinspires.ftc.teamcode.opmodes.tests;

import com.bylazar.camerastream.PanelsCameraStream;
import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.field.HiveCell;
import org.firstinspires.ftc.teamcode.shooter.Turret;
import org.firstinspires.ftc.teamcode.util.RobotTelemetry;
import org.firstinspires.ftc.teamcode.vision.HiveCamera;
import org.firstinspires.ftc.teamcode.vision.HiveGeometry;
import org.firstinspires.ftc.teamcode.vision.HiveWatcher;
import org.firstinspires.ftc.teamcode.vision.TagReading;
import org.firstinspires.ftc.teamcode.vision.TipJudge;

import java.util.Locale;

import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;

/**
 * Turret camera check for the visibility judge (TipJudge): the facing cell, frames counted in the window, how many saw
 * the facing / other cell, camera streaming yes/no, the decision and its reason; plus every hive reading (cell, id,
 * quality, range, height, tag-axis elevations as telemetry), the detection rate and the exposure/gain, live from INIT.
 * Gamepad 1: dpad left/right = BLUE/RED tag ids; dpad up/down = face cell A/B (bench testing), B = back to the cell on
 * the robot's side (Field.cellOnSide from the robot y, like the turret aiming). Only TipJudge.VISIBLE_WINDOW_S,
 * MIN_SEEN_FRAMES and MIN_FRAMES_FOR_GONE are tunable.
 * <p>
 * Focal-length helper (no printer needed): put one cluster in the middle of the image, tape-measure from the lens to
 * the middle of its tag row, set CAL_DISTANCE_IN to that, and press gamepad 1 X to scale FX and FY by
 * CAL_DISTANCE_IN / range (the camera reopens with them). Copy the values into HiveCamera in code afterwards.
 * <p>
 * From PLAY on the turret holds TURRET_HOLD_DEG (default center = facing the back) and the flywheel is off; nothing
 * else moves. Frames count only while the turret is settled. The camera feed streams to Panels (camera stream tab) at
 * STREAM_FPS.
 */
@Configurable
@NextTeleop(name = "Hive Camera Test", group = "test")
public class HiveCameraTest extends NextOpMode {

    /** Tape-measured lens to the middle of a cluster's tag row, inches, for the X (focal length) helper. */
    public static double CAL_DISTANCE_IN = 36;
    /** Turret angle held from PLAY on (robot frame, 0 = forward, + = left, 180 = back); live from Panels. */
    public static double TURRET_HOLD_DEG = Turret.CENTER_DEG;

    /** Frames per second sent to Panels. */
    private static final int STREAM_FPS = 15;

    private final Robot robot;
    private final RobotTelemetry tele;
    private Alliance alliance;
    private boolean xWasDown = false;
    private String calNote = "";
    /** Bench override of the facing cell (dpad up/down); null = the cell on the robot's side. */
    private HiveCell facingOverride = null;
    private HiveCell sideCell = HiveCell.A;

    public HiveCameraTest(Robot robot) {
        super(robot, BulkReadHook.INSTANCE, robot.initCheck());
        this.robot = robot;
        tele = new RobotTelemetry(telemetry);
        robot.bindHardware(hardwareMap);
        robot.initFollower(hardwareMap, Field.startPose(robot.alliance()));
        alliance = robot.alliance();
        openCamera();
        robot.resetInInit();
    }

    /** (Re)open the camera with the current HiveCamera settings and stream it to Panels. */
    private void openCamera() {
        stopStream();
        robot.useHive(HiveCamera.open(hardwareMap, alliance, robot::pose, robot.turret::estimatedDeg, this::facing,
                robot.turret::settled));
        if (robot.hive() instanceof HiveCamera) {
            try {
                PanelsCameraStream.INSTANCE.startStream(((HiveCamera) robot.hive()).streamSource(), STREAM_FPS);
            } catch (RuntimeException | LinkageError ignored) {
                // no stream is fine; the tag telemetry still works
            }
        }
    }

    private static void stopStream() {
        try {
            PanelsCameraStream.INSTANCE.stopStream();
        } catch (RuntimeException | LinkageError ignored) {
            // nothing streaming
        }
    }

    @Override
    public void end() {
        stopStream();
    }

    @Override
    public void start() {
        robot.turret.hold(TURRET_HOLD_DEG);
        robot.flywheel.off();
    }

    @Override
    public void disabledPeriodic() {
        Alliance picked = gamepad1.dpad_left ? Alliance.BLUE : gamepad1.dpad_right ? Alliance.RED : alliance;
        if (picked != alliance) {
            alliance = picked;
            if (robot.hive() instanceof HiveCamera) {
                ((HiveCamera) robot.hive()).setAlliance(alliance);
            }
        }
        facingButtons();
        calButton();
        robot.hive().update();
        show();
    }

    @Override
    public void periodic() {
        robot.turret.hold(TURRET_HOLD_DEG);
        facingButtons();
        calButton();
        show();
    }

    /** dpad up = face A, dpad down = face B, B = back to the robot's side. */
    private void facingButtons() {
        if (gamepad1.dpad_up) {
            facingOverride = HiveCell.A;
        } else if (gamepad1.dpad_down) {
            facingOverride = HiveCell.B;
        } else if (gamepad1.b) {
            facingOverride = null;
        }
    }

    /** The facing cell: the bench override, else the cell on the robot's side of the hive (as the turret aims). */
    private HiveCell facing() {
        if (facingOverride != null) {
            return facingOverride;
        }
        sideCell = Field.cellOnSide(alliance, robot.pose().y(), sideCell);
        return sideCell;
    }

    /** Gamepad 1 X (on press only): FX and FY scaled by CAL_DISTANCE_IN / range, then the camera reopens. */
    private void calButton() {
        boolean down = gamepad1.x;
        boolean pressed = down && !xWasDown;
        xWasDown = down;
        if (!pressed || !(robot.hive() instanceof HiveCamera)) {
            return;
        }
        HiveCamera camera = (HiveCamera) robot.hive();
        double scale = calScale(camera);
        if (!Double.isFinite(scale)) {
            calNote = Double.isFinite(camera.openedFx())
                    ? "X: no cluster in view, nothing changed"
                    : "X: HiveCamera.FX/FY are 0 (SDK intrinsics); set a guess like 500 first";
            return;
        }
        // From the FX the open camera really uses, so pressing X twice does not scale twice.
        HiveCamera.FX = camera.openedFx() * scale;
        HiveCamera.FY = camera.openedFy() * scale;
        openCamera();
        calNote = String.format(Locale.US,
                "X: FX %.1f FY %.1f applied, camera reopened. Copy into HiveCamera in code (Panels resets on restart).",
                HiveCamera.FX, HiveCamera.FY);
    }

    /** Mean CAL_DISTANCE_IN / range over the clusters in the newest frame; NaN with none or without a set FX. */
    private static double calScale(HiveCamera camera) {
        if (!Double.isFinite(camera.openedFx()) || !Double.isFinite(camera.openedFy())) {
            return Double.NaN;
        }
        double sum = 0;
        int count = 0;
        for (TagReading tag : camera.lastReadings()) {
            double range = tag.rangeIn();
            if (Double.isFinite(range) && range > 0) {
                sum += CAL_DISTANCE_IN / range;
                count++;
            }
        }
        return count == 0 ? Double.NaN : sum / count;
    }

    private void show() {
        if (!tele.beginFrame()) {
            return;
        }
        HiveWatcher hive = robot.hive();
        tele.add("alliance", alliance + "   (dpad left = BLUE, right = RED)");
        tele.add("hive", hive.state());
        if (!hive.problem().isEmpty()) {
            tele.add("camera", hive.problem());
        }
        if (hive instanceof HiveCamera) {
            HiveCamera camera = (HiveCamera) hive;
            tele.add("fps", String.format(Locale.US, "detection %.1f / camera %.1f", camera.detectionFps(),
                    camera.fps()));
            tele.add("exposure/gain", camera.controlsStatus());
            HiveCell facing = camera.facing();
            tele.add("facing", String.format(Locale.US, "%s   (%s; dpad up = A, down = B, B button = robot side)",
                    facing == null ? "none" : facing.toString(),
                    facingOverride != null ? "bench override" : "robot side, y " + String.format(Locale.US, "%.1f",
                            robot.pose().y())));
            tele.add("window", String.format(Locale.US,
                    "%d aimed frames in %.2f s   facing seen %d   other seen %d   camera streaming %s   turret %s",
                    camera.framesInWindow(), TipJudge.VISIBLE_WINDOW_S, camera.facingSeenInWindow(),
                    camera.otherSeenInWindow(), camera.streaming() ? "yes" : "NO",
                    camera.lastFrameAimed() ? "settled" : "moving (frames not counted)"));
            tele.add("decision", String.format(Locale.US, "now %s   latched %s (%.1f s ago)   because %s",
                    camera.currentState(), hive.state(), camera.decisionAgeS(), camera.reason()));
            for (HiveCell cell : HiveCell.values()) {
                int seen = camera.seenInWindow(cell);
                double signed = camera.signedElevation(cell);
                String tiltVote = !Double.isFinite(signed) ? "no elevation"
                        : signed > TipJudge.TILT_DEADBAND_DEG ? "up" : signed < -TipJudge.TILT_DEADBAND_DEG ? "down"
                        : "level";
                HiveCell vote = camera.vote(cell);
                String visibility = seen == 0 ? (cell == facing ? "not seen (facing: gone counts as down)" : "not seen")
                        : seen < Math.max(1, TipJudge.MIN_SEEN_FRAMES) ? "flicker" : "seen";
                tele.add("vote " + cell, String.format(Locale.US,
                        "seen %d   signed elev %.1f deg -> %s   visibility %s   => %s",
                        seen, signed, tiltVote, visibility, vote == null ? "no vote" : vote + " up"));
            }
            tele.add("tilt settings", String.format(Locale.US,
                    "axis %d   SIGN A %+.0f B %+.0f   ZERO A %.1f B %.1f   deadband %.1f   rule: >+db up, <-db down,"
                            + " level = visible = up; facing gone in >= %d frames = down",
                    TipJudge.TILT_TAG_AXIS, TipJudge.TILT_SIGN_A, TipJudge.TILT_SIGN_B, TipJudge.TILT_ZERO_A_DEG,
                    TipJudge.TILT_ZERO_B_DEG, TipJudge.TILT_DEADBAND_DEG, Math.max(1, TipJudge.MIN_FRAMES_FOR_GONE)));
            if (!TipJudge.TILT_SIGN_B_CHECKED) {
                tele.add("WARNING", "TILT_SIGN_B is unchecked (cell B never seen yet): with B up its signed elev must"
                        + " be positive; if negative set TipJudge.TILT_SIGN_B = -1; then set TILT_SIGN_B_CHECKED.");
            }
            double[] mount = camera.lastMount();
            double yawDeg = HiveGeometry.cameraYawDeg(mount[2], mount[3]);
            tele.add("pose (x, y only)", String.format(Locale.US,
                    "robot %.1f, %.1f heading %.1f   turret %.1f   camera yaw %.1f deg; not used for judging",
                    mount[0], mount[1], Math.toDegrees(mount[2]), mount[3], yawDeg));
            tele.add("intrinsics", String.format(Locale.US, "open camera FX %.1f FY %.1f   settings FX %.1f FY %.1f"
                            + " CX %.1f CY %.1f", camera.openedFx(), camera.openedFy(), HiveCamera.FX, HiveCamera.FY,
                    HiveCamera.CX, HiveCamera.CY));
            for (HiveCell cell : HiveCell.values()) {
                tele.add("cell " + cell, String.format(Locale.US,
                        "seen %.0f%% of the last %.0f s   Field cell at %.1f, %.1f",
                        camera.seenFraction(cell) * 100, HiveCamera.SEEN_WINDOW_S, Field.cellX(alliance, cell),
                        Field.cellY(alliance, cell)));
            }
            double calScale = calScale(camera);
            for (TagReading tag : camera.lastReadings()) {
                HiveCell cell = TipJudge.cellOf(alliance, tag.id);
                double range = tag.rangeIn();
                double scale = CAL_DISTANCE_IN / range;
                String suggestion = Double.isFinite(camera.openedFx()) && Double.isFinite(scale)
                        ? String.format(Locale.US, "suggested FX %.1f FY %.1f", camera.openedFx() * scale,
                                camera.openedFy() * scale)
                        : "suggested FX/FY: needs FX set";
                tele.add("tag " + tag.id, String.format(Locale.US,
                        "cell %s q%.0f%%   range %.1f in (cal %.1f) %s",
                        cell == null ? "none" : cell.toString(), tag.decisionMargin, range, CAL_DISTANCE_IN,
                        suggestion));
                tele.add("  geometry " + tag.id, String.format(Locale.US,
                        "height %.1f in   elev up %.1f / right %.1f / normal %.1f deg   signed %.1f",
                        tag.worldHeightIn, tag.elevUpDeg, tag.elevRightDeg, tag.elevNormalDeg,
                        cell == null ? Double.NaN : TipJudge.signedElevation(tag, cell)));
                tele.add("  extra " + tag.id, String.format(Locale.US,
                        "field x %.1f y %.1f (only with a real pose)   cam roll/pitch/yaw %.0f/%.0f/%.0f",
                        tag.worldX, tag.worldY, tag.roll, tag.pitch, tag.yaw));
            }
            tele.add("focal helper", Double.isFinite(calScale)
                    ? String.format(Locale.US, "X = scale FX/FY by %.3f and reopen the camera", calScale)
                    : "X = scale FX/FY (needs a cluster in view and FX set)");
            if (!calNote.isEmpty()) {
                tele.add("last X", calNote);
            }
        }
        tele.line("A seen cell votes by its signed elevation (up > +deadband, down < -deadband, level = visible = up);");
        tele.line("the facing cell not seen at all = down. 'latched' keeps the last decision through UNKNOWN.");
        tele.endFrame();
    }
}
