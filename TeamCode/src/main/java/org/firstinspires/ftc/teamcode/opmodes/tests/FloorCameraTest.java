package org.firstinspires.ftc.teamcode.opmodes.tests;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.shooter.Turret;
import org.firstinspires.ftc.teamcode.util.FieldDrawing;
import org.firstinspires.ftc.teamcode.util.RobotTelemetry;
import org.firstinspires.ftc.teamcode.vision.BallFinder;
import org.firstinspires.ftc.teamcode.vision.BallPicker;
import org.firstinspires.ftc.teamcode.vision.FloorBall;
import org.firstinspires.ftc.teamcode.vision.LimelightBallFinder;

import java.util.List;
import java.util.Locale;

import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;

/**
 * Limelight floor check: every pollen detection, where it lands on the field, and the route pickUp would take, live
 * from INIT. Put the robot at start slot 0 for its alliance (the pose starts there). Gamepad 1 dpad left/right =
 * BLUE/RED half. Nothing moves: the turret holds at center and the flywheel is off.
 */
@NextTeleop(name = "Floor Camera Test", group = "test")
public class FloorCameraTest extends NextOpMode {

    private static final String BALL_COLOR = "#FFEB3B";
    private static final String ROUTE_COLOR = "#4CAF50";
    private static final double BALL_DRAW_RADIUS_IN = 2.06;

    private final Robot robot;
    private final RobotTelemetry tele;

    public FloorCameraTest(Robot robot) {
        super(robot, BulkReadHook.INSTANCE, robot.initCheck());
        this.robot = robot;
        tele = new RobotTelemetry(telemetry);
        robot.bindHardware(hardwareMap);
        robot.initFollower(hardwareMap, Field.startPose(robot.alliance()));
        robot.useBalls(LimelightBallFinder.open(hardwareMap));
        robot.resetInInit();
    }

    @Override
    public void start() {
        robot.turret.hold(Turret.CENTER_DEG);
        robot.flywheel.off();
    }

    @Override
    public void disabledPeriodic() {
        if (gamepad1.dpad_left) {
            robot.setAlliance(Alliance.BLUE);
        } else if (gamepad1.dpad_right) {
            robot.setAlliance(Alliance.RED);
        }
        show();
    }

    @Override
    public void periodic() {
        show();
    }

    private void show() {
        Pose pose = robot.pose();
        BallFinder finder = robot.balls();
        List<FloorBall> seen = finder.look(pose);
        List<Pose> route = BallPicker.route(pose, seen, robot.alliance(), BallPicker.MAX_BALLS);
        if (!tele.beginFrame()) {
            return;
        }
        tele.add("alliance", robot.alliance() + "   (dpad left = BLUE, right = RED)");
        if (!finder.problem().isEmpty()) {
            tele.add("Limelight", finder.problem());
        }
        if (finder instanceof LimelightBallFinder) {
            int i = 0;
            for (String line : ((LimelightBallFinder) finder).lastDetections()) {
                tele.add("pollen " + (i++), line);
            }
        }
        tele.add("balls (merged)", seen.size());
        tele.add("route", route.size() + " balls");
        for (FloorBall ball : seen) {
            FieldDrawing.circle(ball.x, ball.y, BALL_DRAW_RADIUS_IN, BALL_COLOR);
        }
        double x = pose.x();
        double y = pose.y();
        for (Pose target : route) {
            FieldDrawing.line(x, y, target.x(), target.y(), ROUTE_COLOR);
            x = target.x();
            y = target.y();
        }
        tele.add("pose", String.format(Locale.US, "%.1f, %.1f", pose.x(), pose.y()));
        tele.line("Tape a ball at a known spot and compare its field position.");
        FieldDrawing.robot(pose);
        tele.endFrame();
    }
}
