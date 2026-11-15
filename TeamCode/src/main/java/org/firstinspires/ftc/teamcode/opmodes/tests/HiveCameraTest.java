package org.firstinspires.ftc.teamcode.opmodes.tests;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.field.HiveCell;
import org.firstinspires.ftc.teamcode.shooter.Turret;
import org.firstinspires.ftc.teamcode.util.RobotTelemetry;
import org.firstinspires.ftc.teamcode.vision.HiveCamera;
import org.firstinspires.ftc.teamcode.vision.HiveWatcher;
import org.firstinspires.ftc.teamcode.vision.TagReading;
import org.firstinspires.ftc.teamcode.vision.TipJudge;

import java.util.Locale;

import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;

/**
 * Turret camera check: every hive tag seen (id, cell, tilt, height, margin) and the judged state, live from INIT.
 * Gamepad 1 dpad left/right = BLUE/RED tag ids. Use it to check the mount, which cluster is A or B, and the tilt
 * sign (TipJudge.UP_TILT_SIGN), and to tune the TipJudge deadbands. Nothing moves: the turret is held at center
 * and the flywheel is off from PLAY on.
 */
@NextTeleop(name = "Hive Camera Test", group = "test")
public class HiveCameraTest extends NextOpMode {

    private final Robot robot;
    private final RobotTelemetry tele;
    private Alliance alliance;

    public HiveCameraTest(Robot robot) {
        super(robot, BulkReadHook.INSTANCE, robot.initCheck());
        this.robot = robot;
        tele = new RobotTelemetry(telemetry);
        robot.bindHardware(hardwareMap);
        robot.initFollower(hardwareMap, Field.startPose(robot.alliance()));
        alliance = robot.alliance();
        robot.useHive(HiveCamera.open(hardwareMap, alliance));
        robot.resetInInit();
    }

    @Override
    public void start() {
        robot.turret.hold(Turret.CENTER_DEG);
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
        robot.hive().update();
        show();
    }

    @Override
    public void periodic() {
        show();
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
            tele.add("fps", String.format(Locale.US, "%.1f", camera.fps()));
            for (TagReading tag : camera.lastReadings()) {
                HiveCell cell = TipJudge.cellOf(alliance, tag.id);
                tele.add("tag " + tag.id, String.format(Locale.US, "%s   tilt %.1f deg   height %.1f in   margin %.0f",
                        cell == null ? "not ours" : "cell " + cell, tag.tiltDeg, tag.heightIn, tag.decisionMargin));
            }
        }
        tele.line("Tip the hive by hand: hive should flip A_UP <-> B_UP within about half a second.");
        tele.endFrame();
    }
}
