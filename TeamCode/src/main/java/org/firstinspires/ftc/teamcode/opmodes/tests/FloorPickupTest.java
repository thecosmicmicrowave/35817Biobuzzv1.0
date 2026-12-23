package org.firstinspires.ftc.teamcode.opmodes.tests;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.commands.FloorCommands;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.shooter.Turret;
import org.firstinspires.ftc.teamcode.util.FieldDrawing;
import org.firstinspires.ftc.teamcode.util.RobotTelemetry;
import org.firstinspires.ftc.teamcode.vision.BallCurve;
import org.firstinspires.ftc.teamcode.vision.BallFinder;
import org.firstinspires.ftc.teamcode.vision.BallGeometry;
import org.firstinspires.ftc.teamcode.vision.BallPicker;
import org.firstinspires.ftc.teamcode.vision.BallPlan;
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
 * Gamepad 1, after PLAY: A = run FloorCommands.pickUp(robot, MAX_BALLS) (wait still, look, sweep left/right while
 * looking if short of balls, plan, one smooth intaking drive sweeping the balls into the intake, still looking and
 * re-planning if it sees more on the way; "run camera" lines show its frames, blurred skips and balls). The pickup
 * records its own pose history every loop. The idle preview is one look
 * straight ahead; it never turns the robot. B = stop it (holds where it is, intake off). Y = reset the pose to the
 * practice pose (carry the robot back to its starting spot first). In INIT and between runs the planned curve is drawn
 * live (looks run back to back, one camera read per loop, so the loop stays fast). Nothing else moves: the turret
 * holds at center and the flywheel is off.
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
    /**
     * Start in practice mode: the planner ignores the virtual field (centre line, walls, hive frame), which is not
     * there on practice tiles. Dpad up toggles it while idle.
     */
    public static boolean PRACTICE_MODE = true;

    /** Seen balls the plan does not take. */
    private static final String BALL_COLOR = "#FFEB3B";
    /** Balls the plan sweeps into the intake. */
    private static final String COVERED_COLOR = "#4CAF50";
    private static final String ROUTE_COLOR = "#2196F3";
    /** Stage 2 and later. */
    private static final String STAGE2_COLOR = "#E040FB";
    /** The intake opening's edges along the curve. */
    private static final String SWATH_COLOR = "#90CAF9";
    private static final int DRAW_EVERY = 4;
    private static final double BALL_DRAW_RADIUS_IN = 1.4;
    /** Nectar (an obstacle, never taken): the ball itself, and the keep-out ring the footprint must stay out of. */
    private static final String NECTAR_COLOR = "#D32F2F";
    private static final String NECTAR_RING_COLOR = "#FF8A80";

    private final Robot robot;
    private final RobotTelemetry tele;
    private Command run;
    private long runStartMs;
    private long runEndMs;
    private boolean wasRunning;
    private List<FloorBall> previewSeen = Collections.emptyList();
    private BallFinder.Look previewLook;
    private Pose previewPose;
    private BallPlan previewCurve = BallPlan.EMPTY;
    private double previewPlanMs;
    private List<String> previewReasons = Collections.emptyList();
    private List<FloorBall> previewNectar = Collections.emptyList();

    public FloorPickupTest(Robot robot) {
        super(robot, BulkReadHook.INSTANCE, robot.initCheck());
        this.robot = robot;
        tele = new RobotTelemetry(telemetry);
        robot.bindHardware(hardwareMap);
        robot.setAlliance(Alliance.BLUE);
        robot.initFollower(hardwareMap, practicePose());
        robot.useBalls(LimelightBallFinder.open(hardwareMap));
        robot.resetInInit();
        BallPicker.practice = PRACTICE_MODE;
    }

    /** Toggle practice mode (no virtual centre line, walls or hive frame). */
    private void togglePractice() {
        BallPicker.practice = !BallPicker.practice;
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
        if (gamepad1.dpadUpWasPressed()) {
            togglePractice();
        }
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
        } else if (gamepad1.dpadUpWasPressed() && !running) {
            togglePractice();
        }

        if (!running) {
            preview();
        }
        show();
    }

    @Override
    public void end() {
        BallPicker.practice = false;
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
        // One look spread over loops (one camera read a loop, no sleeping); plan once each look finishes, then start
        // the next. Telemetry and drawing show the last finished look.
        if (previewLook == null) {
            previewPose = robot.pose();
            previewLook = robot.balls().startLook(previewPose);
        }
        List<FloorBall> seen;
        try {
            seen = previewLook.poll();
        } catch (RuntimeException e) {
            seen = Collections.emptyList();
        }
        if (seen == null) {
            return;
        }
        try {
            previewNectar = previewLook.nectar();
        } catch (RuntimeException e) {
            previewNectar = Collections.emptyList();
        }
        previewLook = null;
        Pose pose = previewPose;
        previewSeen = seen;
        long t0 = System.nanoTime();
        previewCurve = BallPicker.plan(pose, previewSeen, previewNectar, robot.alliance(), MAX_BALLS);
        previewCurve.samples();
        previewPlanMs = (System.nanoTime() - t0) / 1e6;
        previewReasons = BallPicker.whyNot(pose, previewSeen, previewNectar, robot.alliance(), MAX_BALLS,
                previewCurve.covered());
    }

    /**
     * Seen balls (yellow), the ones the plan takes (green, over them), the curve (blue) and the intake opening's edges
     * at the front bumper along it (light blue). Every DRAW_EVERY-th sample and the end: a few dozen lines a frame.
     */
    static void drawPlan(List<FloorBall> seen, List<FloorBall> covered, List<BallCurve> stages) {
        for (FloorBall ball : seen) {
            FieldDrawing.circle(ball.x, ball.y, BALL_DRAW_RADIUS_IN, BALL_COLOR);
        }
        for (FloorBall ball : covered) {
            FieldDrawing.circle(ball.x, ball.y, BALL_DRAW_RADIUS_IN, COVERED_COLOR);
        }
        for (int s = 0; s < stages.size(); s++) {
            String color = s == 0 ? ROUTE_COLOR : STAGE2_COLOR;
            BallCurve stage = stages.get(s);
            if (stage.backup() > 0) {
                // The straight back-up, in the stage colour.
                Pose a = stage.backupStart();
                Pose b = stage.backupEnd();
                FieldDrawing.line(a.x(), a.y(), b.x(), b.y(), color);
            }
            drawCurve(stage.samples(), color);
        }
    }

    /**
     * Nectar (dark red, its real size) with its keep-out ring (light red, NECTAR_RADIUS_IN + NECTAR_MARGIN_IN: no part
     * of the footprint may enter it).
     */
    static void drawNectar(List<FloorBall> nectar) {
        double ring = BallGeometry.NECTAR_RADIUS_IN + BallPicker.NECTAR_MARGIN_IN;
        for (FloorBall n : nectar) {
            FieldDrawing.circle(n.x, n.y, BallGeometry.NECTAR_RADIUS_IN, NECTAR_COLOR);
            FieldDrawing.circle(n.x, n.y, ring, NECTAR_RING_COLOR);
        }
    }

    /** One stage's curve and its intake swath edges, every DRAW_EVERY-th sample and the end. */
    private static void drawCurve(List<Pose> curve, String color) {
        double half = BallPicker.INTAKE_WIDTH_IN / 2;
        for (int i = 0; i + 1 < curve.size(); i += DRAW_EVERY) {
            int j = Math.min(i + DRAW_EVERY, curve.size() - 1);
            Pose a = curve.get(i);
            Pose b = curve.get(j);
            FieldDrawing.line(a.x(), a.y(), b.x(), b.y(), color);
            for (int side = -1; side <= 1; side += 2) {
                FieldDrawing.line(edgeX(a, side * half), edgeY(a, side * half), edgeX(b, side * half),
                        edgeY(b, side * half), SWATH_COLOR);
            }
        }
    }

    /** The point at the front bumper, `left` in to the left of the centre line, for a robot at p. */
    private static double edgeX(Pose p, double left) {
        return p.x() + Field.ROBOT_FRONT_IN * Math.cos(p.heading()) - left * Math.sin(p.heading());
    }

    private static double edgeY(Pose p, double left) {
        return p.y() + Field.ROBOT_FRONT_IN * Math.sin(p.heading()) + left * Math.cos(p.heading());
    }

    /** One line per seen ball the plan does not take, with why (worked out once per plan, not here). */
    private void showReasons(List<FloorBall> seen, List<String> reasons) {
        for (int i = 0; i < seen.size() && i < reasons.size(); i++) {
            if (!reasons.get(i).isEmpty()) {
                tele.detail("not taken " + i, String.format(Locale.US, "(%.1f, %.1f) %s", seen.get(i).x,
                        seen.get(i).y, reasons.get(i)));
            }
        }
    }

    private void show() {
        if (!tele.beginFrame()) {
            return;
        }
        boolean running = run != null && run.isScheduled();
        Pose pose = robot.pose();
        tele.add("state", running ? "RUNNING (B = stop)" : "idle (A = pick up, Y = reset pose)");
        tele.add("field", BallPicker.practice
                ? "PRACTICE: no centre line / walls / hive frame (dpad up = real field)"
                : "real field: centre line, walls, hive frame (dpad up = practice)");
        BallFinder finder = robot.balls();
        if (!finder.problem().isEmpty()) {
            tele.add("Limelight", finder.problem());
        }
        if (run != null) {
            long end = running ? System.currentTimeMillis() : runEndMs;
            tele.add("last run", String.format(Locale.US, "%.1f s, %d look(s) saw %d, takes %d with %d path(s),"
                    + " planned in %.1f ms, %d re-plan(s) while driving", (end - runStartMs) / 1000.0,
                    FloorCommands.lastScanLooks(), FloorCommands.lastSeen().size(), FloorCommands.lastCovered().size(),
                    FloorCommands.lastRoute().size(), FloorCommands.lastPlanMs(), FloorCommands.lastReplans()));
            String why = FloorCommands.lastSafetyReason();
            tele.add("safety", String.format(Locale.US, "%d safety re-plan(s)%s", FloorCommands.lastSafetyReplans(),
                    why.isEmpty() ? "" : " (last: " + why + ")"));
            if (!FloorCommands.lastNectarNote().isEmpty()) {
                tele.add("nectar", FloorCommands.lastNectarNote());
            }
            int line = 0;
            for (String camera : FloorCommands.lastWatchLines()) {
                tele.detail("run camera " + (line++), camera);
            }
            int i = 0;
            for (String stage : FloorCommands.stageLines(FloorCommands.lastStages())) {
                tele.detail("run stage " + (i++), stage);
            }
            i = 0;
            for (Pose target : FloorCommands.lastRoute()) {
                tele.detail("aim " + (i++), String.format(Locale.US, "%.1f, %.1f, %.0f deg",
                        target.x(), target.y(), Math.toDegrees(target.heading())));
            }
            showReasons(FloorCommands.lastSeen(), FloorCommands.lastReasons());
        }
        if (!running) {
            tele.add("preview", "saw " + previewSeen.size() + ", takes " + previewCurve.covered().size()                    + " with " + previewCurve.stageCount() + " path(s)"
                    + String.format(Locale.US, ", plan %.1f ms", previewPlanMs));
            int st = 0;
            for (String stage : FloorCommands.stageLines(previewCurve.stages())) {
                tele.detail("preview stage " + (st++), stage);
            }
            showReasons(previewSeen, previewReasons);
            if (!previewNectar.isEmpty()) {
                tele.add("preview nectar", previewNectar.size() + " seen (kept clear of)");
            }
            if (finder instanceof LimelightBallFinder) {
                int i = 0;
                for (String line : ((LimelightBallFinder) finder).lastDetections()) {
                    tele.detail("pollen " + (i++), line);
                }
            }
        }
        tele.add("pose", String.format(Locale.US, "%.1f, %.1f, %.1f deg",
                pose.x(), pose.y(), Math.toDegrees(pose.heading())));

        drawPlan(running ? FloorCommands.lastSeen() : previewSeen,
                running ? FloorCommands.lastCovered() : previewCurve.covered(),
                running ? FloorCommands.lastStages() : previewCurve.stages());
        drawNectar(running ? FloorCommands.lastNectar() : previewNectar);
        FieldDrawing.obstacles();
        FieldDrawing.robot(pose);
        tele.endFrame();
    }
}
