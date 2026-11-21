package org.firstinspires.ftc.teamcode.opmodes.tests;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.commands.FloorCommands;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.shooter.Turret;
import org.firstinspires.ftc.teamcode.util.FieldDrawing;
import org.firstinspires.ftc.teamcode.util.RobotTelemetry;
import org.firstinspires.ftc.teamcode.vision.BallFinder;
import org.firstinspires.ftc.teamcode.vision.BallPicker;
import org.firstinspires.ftc.teamcode.vision.FloorBall;
import org.firstinspires.ftc.teamcode.vision.LimelightBallFinder;

import java.util.Collections;
import java.util.List;
import java.util.Locale;

import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;

/**
 * Floor pickup on practice tiles, no field needed. The robot believes it starts at the open blue-half practice pose
 * (PRACTICE_X, PRACTICE_Y, PRACTICE_HEADING_DEG), far from every virtual wall and the hive frame, so balls laid out
 * on the tiles in front of it plan a route. Put balls 15-50 in in front of the robot.
 * <p>
 * Gamepad 1, after PLAY: A = run FloorCommands.pickUp(robot, MAX_BALLS) (wait still, look, plan, turn + drive + intake
 * per ball). B = stop it (holds where it is, intake off). Y = reset the pose to the practice pose (carry the robot back
 * to its starting spot first). In INIT and between runs the planned route is drawn live (a look per loop, so the
 * loop is slow while idle). Nothing else moves: the turret holds at center and the flywheel is off.
 */
@Configurable
@NextTeleop(name = "Floor Pickup Test", group = "test")
public class FloorPickupTest extends NextOpMode {

    /** Practice pose: blue half, open floor, facing +y (up the field). */
    public static double PRACTICE_X = 110;
    public static double PRACTICE_Y = 30;
    public static double PRACTICE_HEADING_DEG = 90;
    /** Balls per run (the hopper's free room on the real robot). */
    public static int MAX_BALLS = 4;

    private static final String BALL_COLOR = "#FFEB3B";
    private static final String ROUTE_COLOR = "#4CAF50";
    private static final double BALL_DRAW_RADIUS_IN = 1.4;

    private final Robot robot;
    private final RobotTelemetry tele;
    private Command run;
    private long runStartMs;
    private long runEndMs;
    private boolean wasRunning;
    private List<FloorBall> previewSeen = Collections.emptyList();
    private List<Pose> previewRoute = Collections.emptyList();

    public FloorPickupTest(Robot robot) {
        super(robot, BulkReadHook.INSTANCE, robot.initCheck());
        this.robot = robot;
        tele = new RobotTelemetry(telemetry);
        robot.bindHardware(hardwareMap);
        robot.setAlliance(Alliance.BLUE);
        robot.initFollower(hardwareMap, practicePose());
        robot.useBalls(LimelightBallFinder.open(hardwareMap));
        robot.resetInInit();
    }

    private static Pose practicePose() {
        return new Pose(PRACTICE_X, PRACTICE_Y, Math.toRadians(PRACTICE_HEADING_DEG));
    }

    @Override
    public void start() {
        robot.turret.hold(Turret.CENTER_DEG);
        robot.flywheel.off();
        robot.follower().hold(robot.pose());
    }

    @Override
    public void disabledPeriodic() {
        preview();
        show();
    }

    @Override
    public void periodic() {
        boolean running = run != null && run.isScheduled();
        if (wasRunning && !running) {
            runEndMs = System.currentTimeMillis();
        }
        wasRunning = running;

        if (gamepad1.aWasPressed() && !running) {
            run = FloorCommands.pickUp(robot, MAX_BALLS);
            run.schedule();
            runStartMs = System.currentTimeMillis();
            runEndMs = 0;
            running = true;
            wasRunning = true;
        } else if (gamepad1.bWasPressed() && running) {
            stopRun();
            running = false;
        } else if (gamepad1.yWasPressed() && !running) {
            robot.follower().setPose(practicePose());
            robot.follower().hold(practicePose());
        }

        if (!running) {
            preview();
        }
        show();
    }

    @Override
    public void end() {
        if (run != null && run.isScheduled()) {
            run.cancel();
        }
    }

    private void stopRun() {
        run.cancel();
        robot.intake.stopIntake().schedule();
        robot.follower().hold(robot.pose());
        runEndMs = System.currentTimeMillis();
        wasRunning = false;
    }

    /** One look + plan from the current pose, for the drawing only (the run does its own look when A is pressed). */
    private void preview() {
        Pose pose = robot.pose();
        BallFinder finder = robot.balls();
        previewSeen = finder.look(pose);
        previewRoute = BallPicker.route(pose, previewSeen, robot.alliance(), MAX_BALLS);
    }

    private void show() {
        if (!tele.beginFrame()) {
            return;
        }
        boolean running = run != null && run.isScheduled();
        Pose pose = robot.pose();
        tele.add("state", running ? "RUNNING (B = stop)" : "idle (A = pick up, Y = reset pose)");
        BallFinder finder = robot.balls();
        if (!finder.problem().isEmpty()) {
            tele.add("Limelight", finder.problem());
        }
        if (run != null) {
            long end = running ? System.currentTimeMillis() : runEndMs;
            tele.add("last run", String.format(Locale.US, "%.1f s, saw %d, planned %d",
                    (end - runStartMs) / 1000.0, FloorCommands.lastSeen().size(), FloorCommands.lastRoute().size()));
            int i = 0;
            for (Pose target : FloorCommands.lastRoute()) {
                tele.detail("target " + (i++), String.format(Locale.US, "%.1f, %.1f, %.0f deg",
                        target.x(), target.y(), Math.toDegrees(target.heading())));
            }
        }
        if (!running) {
            tele.add("preview", "saw " + previewSeen.size() + ", route " + previewRoute.size());
            if (finder instanceof LimelightBallFinder) {
                int i = 0;
                for (String line : ((LimelightBallFinder) finder).lastDetections()) {
                    tele.detail("pollen " + (i++), line);
                }
            }
        }
        tele.add("pose", String.format(Locale.US, "%.1f, %.1f, %.1f deg",
                pose.x(), pose.y(), Math.toDegrees(pose.heading())));

        List<FloorBall> balls = running ? FloorCommands.lastSeen() : previewSeen;
        List<Pose> route = running ? FloorCommands.lastRoute() : previewRoute;
        for (FloorBall ball : balls) {
            FieldDrawing.circle(ball.x, ball.y, BALL_DRAW_RADIUS_IN, BALL_COLOR);
        }
        double x = pose.x();
        double y = pose.y();
        for (Pose target : route) {
            FieldDrawing.line(x, y, target.x(), target.y(), ROUTE_COLOR);
            x = target.x();
            y = target.y();
        }
        FieldDrawing.robot(pose);
        tele.endFrame();
    }
}
