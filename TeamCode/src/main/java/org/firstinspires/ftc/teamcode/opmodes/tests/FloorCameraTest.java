package org.firstinspires.ftc.teamcode.opmodes.tests;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.shooter.Turret;
import org.firstinspires.ftc.teamcode.util.FieldDrawing;
import org.firstinspires.ftc.teamcode.util.RobotTelemetry;
import org.firstinspires.ftc.teamcode.vision.BallFinder;
import org.firstinspires.ftc.teamcode.vision.BallGeometry;
import org.firstinspires.ftc.teamcode.vision.BallPicker;
import org.firstinspires.ftc.teamcode.vision.BallPlan;
import org.firstinspires.ftc.teamcode.vision.FloorBall;
import org.firstinspires.ftc.teamcode.vision.LimelightBallFinder;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;

/**
 * Limelight floor check: every pollen detection, where it lands on the field, and the route pickUp would take, live
 * from INIT. Put the robot at start slot 0 for its alliance (the pose starts there). Gamepad 1 dpad left/right =
 * BLUE/RED half. Nothing moves: the turret holds at center and the flywheel is off.
 * <p>
 * Pitch calibration: put ONE ball straight ahead of the robot with its centre CAL_BUMPER_TO_BALL_IN in front of the
 * front bumper (measure along the floor, centre line of the robot). Telemetry shows the CAM_PITCH_DOWN_DEG that
 * would put it there; press X to use it (then copy it into BallGeometry.CAM_PITCH_DOWN_DEG in code or Panels).
 */
@Configurable
@NextTeleop(name = "Floor Camera Test", group = "test")
public class FloorCameraTest extends NextOpMode {

    /** Calibration: front bumper to the ball centre, along the floor, inches. */
    public static double CAL_BUMPER_TO_BALL_IN = 24;
    /** Calibration uses the ball nearest straight ahead, if it is within this many degrees of centre. */
    public static double CAL_MAX_TX_DEG = 3;


    private final Robot robot;
    private final RobotTelemetry tele;
    private BallFinder.Look look;
    private Pose lookPose;
    private List<FloorBall> seen = new ArrayList<>();
    /** The nectar the last look saw (drawn; the plan keeps clear of it). */
    private List<FloorBall> nectar = new ArrayList<>();
    private BallPlan route = BallPlan.EMPTY;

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

    /** CAM_PITCH_DOWN_DEG that puts the ball nearest straight ahead at the measured distance, or NaN. */
    private double suggestedPitch(BallFinder finder) {
        if (!(finder instanceof LimelightBallFinder)) {
            return Double.NaN;
        }
        double[] best = null;
        for (double[] a : ((LimelightBallFinder) finder).lastAngles()) {
            if (Math.abs(a[0]) <= CAL_MAX_TX_DEG && (best == null || Math.abs(a[0]) < Math.abs(best[0]))) {
                best = a;
            }
        }
        if (best == null) {
            return Double.NaN;
        }
        double lensForward = CAL_BUMPER_TO_BALL_IN + Field.ROBOT_FRONT_IN - BallGeometry.CAM_FORWARD_IN;
        return BallGeometry.pitchForDistance(best[1], lensForward);
    }

    /**
     * One look spread over loops (one camera read a loop, no sleeping); plan once each look finishes, then start the
     * next. Shows the last finished look.
     */
    private void lookOn(BallFinder finder) {
        if (look == null) {
            lookPose = robot.pose();
            look = finder.startLook(lookPose);
        }
        List<FloorBall> got;
        try {
            got = look.poll();
        } catch (RuntimeException e) {
            got = new ArrayList<>();
        }
        if (got == null) {
            return;
        }
        try {
            nectar = look.nectar();
        } catch (RuntimeException e) {
            nectar = new ArrayList<>();
        }
        look = null;
        seen = got;
        route = BallPicker.plan(lookPose, seen, nectar, robot.alliance(), BallPicker.MAX_BALLS);
        route.samples();
    }

    private void show() {
        Pose pose = robot.pose();
        BallFinder finder = robot.balls();
        lookOn(finder);
        double pitch = suggestedPitch(finder);
        if (gamepad1.xWasPressed() && !Double.isNaN(pitch)) {
            BallGeometry.CAM_PITCH_DOWN_DEG = pitch;
        }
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
        tele.add("pitch", String.format(Locale.US, "now %.2f deg, ball at %.1f in from bumper says %s (X = use it)",
                BallGeometry.CAM_PITCH_DOWN_DEG, CAL_BUMPER_TO_BALL_IN, Double.isNaN(pitch) ? "no ball straight ahead"
                        : String.format(Locale.US, "%.2f deg", pitch)));
        tele.add("balls (merged)", seen.size());
        tele.add("route", "takes " + route.covered().size() + " with " + route.stageCount() + " path(s)");
        tele.add("nectar", nectar.size());
        FloorPickupTest.drawPlan(seen, route.covered(), route.stages());
        FloorPickupTest.drawNectar(nectar);
        tele.add("pose", String.format(Locale.US, "%.1f, %.1f", pose.x(), pose.y()));
        tele.line("Tape a ball at a known spot and compare its field position.");
        FieldDrawing.robot(pose);
        tele.endFrame();
    }
}
