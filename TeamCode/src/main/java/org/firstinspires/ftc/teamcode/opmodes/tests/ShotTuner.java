package org.firstinspires.ftc.teamcode.opmodes.tests;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.commands.ShootCommands;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.field.HiveCell;
import org.firstinspires.ftc.teamcode.input.DriverInput;
import org.firstinspires.ftc.teamcode.shooter.Hood;
import org.firstinspires.ftc.teamcode.shooter.ShotTable;
import org.firstinspires.ftc.teamcode.tuning.ButtonArming;
import org.firstinspires.ftc.teamcode.tuning.ShotTunerLog;
import org.firstinspires.ftc.teamcode.util.FieldDrawing;
import org.firstinspires.ftc.teamcode.util.RobotTelemetry;

import java.io.File;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Map;

import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;

/**
 * Manual shot tuner (spec 7.3). The robot never drives itself: drive it anywhere by hand and tune there.
 * INIT: gamepad 1 dpad left/right = BLUE/RED (locked while an auto pose waits for Main TeleOp), gamepad 2 B / X / dpad
 * = start slot (as in Main TeleOp; slot 0 unless picked).
 * After PLAY, gamepad 1 (a button held through PLAY does nothing until it is released):
 *   sticks = field-centric drive
 *   B = load RPM + hood for here (the saved row at this distance, else ShotTable)
 *   A = save RPM + hood at this distance (a re-save at the same whole inch overwrites)
 *   dpad up/down = RPM +-RPM_STEP      dpad right/left = hood +-HOOD_STEP
 *   RT hold = shoot (at least MIN_SHOT_RPM)    LB = intake    RB = eject
 * Always aims at cell A. Saves are appended to /sdcard/FIRST/shot-tuner.csv, keyed by the distance rounded to the inch.
 */
@Configurable
@NextTeleop(name = "Shot Tuner", group = "test")
public class ShotTuner extends NextOpMode {

    /** Applied only when the result is finite. */
    public static double RPM_STEP = 25;
    /** Applied only when the result is finite. */
    public static double HOOD_STEP = 0.005;
    /** Telemetry warns below this. Only after PLAY: the battery is not read in INIT. */
    public static double MIN_BATTERY_V = 12.0;
    /** RT shoots only at or above this target rpm (well below the lowest ShotTable RPM). Below 500 or not finite: 1000. */
    public static double MIN_SHOT_RPM = 1000;

    private static final File FILE = new File(AppUtil.FIRST_FOLDER, "shot-tuner.csv");
    private static final double DEFAULT_MIN_SHOT_RPM = 1000;
    private static final double LOWEST_MIN_SHOT_RPM = 500;
    /** After a save, "coasting down" while the measured rpm is above this. */
    private static final double STOPPED_RPM = 100;
    private static final double SAVED_RADIUS_IN = 1.5;
    private static final String SAVED_COLOR = "#4CAF50";

    private final Robot robot;
    private final RobotTelemetry tele;
    private final CommandGamepad pad;
    private final ShotTunerLog log = new ShotTunerLog(FILE);
    /** Every row in the file plus this session's saves. */
    private final List<ShotTunerLog.Row> rows;
    /** The latest row per nominal (refreshTables). */
    private Map<Double, ShotTunerLog.Row> latest;

    private String pointTable = "";
    private String saveError = "";
    private double rpm = 0;
    private double hood = Hood.stowPosition();
    /** Where rpm and hood were loaded from; "" before the first B. */
    private String seedSource = "";

    private final ButtonArming aButton = new ButtonArming(() -> gamepad1.aWasPressed(), () -> gamepad1.a);
    private final ButtonArming bButton = new ButtonArming(() -> gamepad1.bWasPressed(), () -> gamepad1.b);
    private final ButtonArming rtButton = new ButtonArming(() -> gamepad1.right_trigger > 0.5);
    private final ButtonArming lbButton = new ButtonArming(() -> gamepad1.left_bumper);
    private final ButtonArming rbButton = new ButtonArming(() -> gamepad1.right_bumper);
    private final ButtonArming upButton = new ButtonArming(() -> gamepad1.dpad_up);
    private final ButtonArming downButton = new ButtonArming(() -> gamepad1.dpad_down);
    private final ButtonArming leftButton = new ButtonArming(() -> gamepad1.dpad_left);
    private final ButtonArming rightButton = new ButtonArming(() -> gamepad1.dpad_right);
    private final ButtonArming[] bindingButtons = {
            rtButton, lbButton, rbButton, upButton, downButton, leftButton, rightButton};

    /** rtShoots() was true last loop. */
    private boolean volleyHeld = false;
    /** The wheel has been at speed for the volley's target since the volley (re)started. */
    private boolean volleyLive = false;
    /** The target rpm the current volley is measured at. */
    private double volleyRpm = Double.NaN;
    private double volleyMinRpm = Double.NaN;

    public ShotTuner(Robot robot) {
        super(robot, BulkReadHook.INSTANCE, robot.initCheck());
        this.robot = robot;
        tele = new RobotTelemetry(telemetry);
        robot.bindHardware(hardwareMap);
        robot.setCell(HiveCell.A);
        robot.setRestartSlot(0);
        robot.initFollower(hardwareMap, Field.startPose(robot.alliance()));

        rows = new ArrayList<>(log.load());
        refreshTables();

        pad = new CommandGamepad(gamepad1);
        pad.rightTrigger().isOver(0.5).and(() -> rtShoots()).whileTrue(ShootCommands.whileHeld(robot));
        pad.leftBumper().and(lbButton::armed).whileTrue(robot.intake.intakeManual());
        pad.rightBumper().and(rbButton::armed).whileTrue(robot.intake.eject());
        pad.dpadUp().and(upButton::armed).onTrue(Commands.instant(() -> stepRpm(RPM_STEP)));
        pad.dpadDown().and(downButton::armed).onTrue(Commands.instant(() -> stepRpm(-RPM_STEP)));
        pad.dpadRight().and(rightButton::armed).onTrue(Commands.instant(() -> stepHood(HOOD_STEP)));
        pad.dpadLeft().and(leftButton::armed).onTrue(Commands.instant(() -> stepHood(-HOOD_STEP)));
    }

    @Override
    public void disabledPeriodic() {
        if (!robot.hasAutoHandoff()) {
            if (gamepad1.dpad_left) {
                robot.setAlliance(Alliance.BLUE);
            } else if (gamepad1.dpad_right) {
                robot.setAlliance(Alliance.RED);
            }
        }
        if (gamepad2.b) {
            robot.setRestartSlot(0);
        } else if (gamepad2.dpad_right) {
            robot.setRestartSlot(1);
        } else if (gamepad2.dpad_left) {
            robot.setRestartSlot(2);
        } else if (gamepad2.dpad_up) {
            robot.setRestartSlot(3);
        } else if (gamepad2.dpad_down) {
            robot.setRestartSlot(4);
        } else if (gamepad2.x) {
            robot.setRestartSlot(5);
        }
        if (!tele.beginFrame()) {
            return;
        }
        tele.line("Shot Tuner never drives itself: drive by hand, B = load values for here, tune, A = save.");
        tele.line("The robot must stand exactly at the picked start slot at PLAY (localization starts there).");
        tele.line("Keep ShotTable.RPM_SCALE = 1.0 while tuning: saved RPM includes the scale.");
        tele.line(String.format(Locale.US, "RT shoots only while the target rpm is at least MIN_SHOT_RPM (%.0f; it is "
                + "0 until the first B).", minShotRpm()));
        tele.line("RT force-feeds after 2 s even if the wheel is not at speed: check the flywheel encoder sign and run "
                + "the Flywheel Tuner first.");
        if (robot.hasAutoHandoff()) {
            tele.line("Alliance locked: an auto ran and its end pose is waiting for Main TeleOp.");
        }
        tele.add("alliance", robot.alliance() + (robot.hasAutoHandoff() ? "   (locked)"
                : "   (dpad left = BLUE, right = RED)"));
        tele.add("start slot", robot.restartSlot() + " " + Field.RESTART_SLOT_NAMES[robot.restartSlot()]
                + "   (gamepad 2: B / X / dpad)");
        tele.add("saved spots", latest.size());
        tele.line(String.format(Locale.US, "ShotTable fit: rpm degree %d, hood degree %d (0 = interpolate)%s",
                ShotTable.rpmDegree(), ShotTable.hoodDegree(), ShotTable.QUARTIC_FIT ? " QUARTIC_FIT on" : ""));
        for (String miss : ShotTable.fitMisses()) {
            tele.line("  " + miss);
        }
        addTables();
        drawField(Field.restartPose(robot.alliance(), robot.restartSlot()));
        tele.endFrame();
    }

    @Override
    public void start() {
        robot.resetPoseToStart();
        robot.reset();
        robot.flywheel.fixed(() -> rpm);
        setHood(Hood.stowPosition());
        aButton.start();
        bButton.start();
        for (ButtonArming button : bindingButtons) {
            button.start();
        }
    }

    @Override
    public void periodic() {
        if (bButton.poll()) {
            loadHere();
        }
        if (aButton.poll()) {
            save();
        }
        for (ButtonArming button : bindingButtons) {
            button.poll();
        }
        drive();
        trackVolley();
        pushTelemetry();
    }

    @Override
    public void end() {
        robot.flywheel.reset();
    }

    /** The save key: the shot distance rounded to the whole inch. */
    private double nominalHere() {
        return Math.round(robot.shot().distanceIn);
    }

    /** RPM and hood from the saved row at this distance, else from ShotTable. */
    private void loadHere() {
        double distance = robot.shot().distanceIn;
        if (!Double.isFinite(distance)) {
            return;
        }
        ShotTunerLog.Row saved = latest.get(nominalHere());
        if (saved != null && Double.isFinite(saved.rpm) && saved.rpm >= 0 && Double.isFinite(saved.hood)) {
            setRpm(saved.rpm);
            setHood(saved.hood);
            seedSource = String.format(Locale.US, "saved row %.0f in", saved.nominalIn);
        } else {
            setRpm(ShotTable.rpm(distance));
            setHood(ShotTable.hood(distance));
            seedSource = String.format(Locale.US, "table at %.1f in", distance);
        }
    }

    /** Appends a row for this distance; nothing is saved before the first B (rpm 0). */
    private void save() {
        double distance = robot.shot().distanceIn;
        if (!Double.isFinite(distance) || rpm < minShotRpm()) {
            saveError = "nothing to save: press B first";
            return;
        }
        Pose release = Field.forAlliance(robot.alliance(),
                new Pose(robot.shot().releaseX, robot.shot().releaseY, 0));
        ShotTunerLog.Row row = new ShotTunerLog.Row(nominalHere(), distance, rpm, hood,
                robot.battery.volts(), volleyMinRpm, robot.alliance().name(), release.x(), release.y());
        try {
            log.append(row);
        } catch (IOException e) {
            saveError = e.toString();
            return;
        }
        saveError = "";
        rows.add(row);
        refreshTables();
    }

    /** HOLD clamps to the hood limits; clamp here too so the value shown and saved is the one the servo gets. */
    private void setHood(double position) {
        hood = Hood.clampToTravel(position);
        robot.hood.hold(hood);
    }

    /** Dpad rpm step, applied only when the result is finite; never below 0. */
    private void stepRpm(double step) {
        double next = rpm + step;
        if (Double.isFinite(next)) {
            setRpm(Math.max(0, next));
        }
    }

    /**
     * Every target rpm change goes through here: a change restarts the volley minimum, RT held or not, so a saved
     * min_rpm was always measured at the saved rpm.
     */
    private void setRpm(double target) {
        if (target != rpm) {
            volleyMinRpm = Double.NaN;
        }
        rpm = target;
    }

    /** Dpad hood step, applied only when the result is finite (setHood clamps it). */
    private void stepHood(double step) {
        double next = hood + step;
        if (Double.isFinite(next)) {
            setHood(next);
        }
    }

    /** MIN_SHOT_RPM when finite and at least 500, else 1000. */
    private static double minShotRpm() {
        double min = MIN_SHOT_RPM;
        return Double.isFinite(min) && min >= LOWEST_MIN_SHOT_RPM ? min : DEFAULT_MIN_SHOT_RPM;
    }

    /** The RT binding's full condition, also what trackVolley counts as held. */
    private boolean rtShoots() {
        return gamepad1.right_trigger > 0.5 && rtButton.armed() && Double.isFinite(rpm) && rpm >= minShotRpm();
    }

    /** Main TeleOp's field-centric drive. */
    private void drive() {
        double flip = robot.alliance() == Alliance.RED ? -1 : 1;
        double scale = DriverInput.stickScale(gamepad1.left_stick_x, gamepad1.left_stick_y);
        DrivePowers powers = ManualDrive.fieldCentric(
                flip * gamepad1.left_stick_y * scale,
                flip * gamepad1.left_stick_x * scale,
                -DriverInput.turn(gamepad1.right_stick_x),
                robot.pose().heading());
        ManualDrive.driveOrHold(robot.follower(), powers);
    }

    /**
     * Lowest flywheel RPM while RT shoots: the dip of the last volley. A new volley, or a target change during one,
     * starts over, so a volley that never reaches its target records NaN (setRpm also clears it on any target change).
     */
    private void trackVolley() {
        if (!rtShoots()) {
            volleyHeld = false;
            volleyLive = false;
            return;
        }
        if (!volleyHeld || rpm != volleyRpm) {
            volleyHeld = true;
            volleyLive = false;
            volleyRpm = rpm;
            volleyMinRpm = Double.NaN;
        }
        if (!volleyLive && robot.flywheel.atSpeed() && robot.flywheel.targetRpm() == rpm) {
            volleyLive = true;
        }
        if (volleyLive) {
            double now = robot.flywheel.rpm();
            volleyMinRpm = Double.isNaN(volleyMinRpm) ? now : Math.min(volleyMinRpm, now);
        }
    }

    private void pushTelemetry() {
        if (!tele.beginFrame()) {
            return;
        }
        double volts = robot.battery.volts();
        if (volts < MIN_BATTERY_V) {
            tele.line(String.format(Locale.US, "BATTERY LOW (%.2f V): swap it, robot back to the start slot, "
                    + "INIT again. Saves are kept.", volts));
        }
        double nominal = nominalHere();
        tele.add("distance (in)", String.format(Locale.US, "%.1f   saves as %.0f%s", robot.shot().distanceIn,
                nominal, latest.containsKey(nominal) ? " (overwrites a save)" : ""));
        tele.add("rpm", String.format(Locale.US, "target %.0f   now %.0f   last volley min %.0f",
                rpm, robot.flywheel.rpm(), volleyMinRpm));
        if (rpm == 0 && Math.abs(robot.flywheel.rpm()) > STOPPED_RPM) {
            tele.line("flywheel coasting down");
        }
        tele.add("hood", String.format(Locale.US, "%.3f", hood));
        if (!seedSource.isEmpty()) {
            tele.add("loaded from", seedSource);
        }
        tele.add("saved spots", latest.size());
        tele.add("battery (V)", String.format(Locale.US, "%.2f", volts));
        tele.add("OctoQuad bad reads", robot.flywheel.badReads());
        if (!saveError.isEmpty()) {
            tele.add("NOT SAVED", saveError);
        }
        tele.line("Always aims at cell A. If the hive tips, tip it back by hand.");
        tele.line("sticks drive   B load here   A save   RT shoot   LB intake   RB eject   dpad RPM / hood");
        addTables();
        drawField(robot.pose());
        tele.endFrame();
    }

    private void addTables() {
        if (rows.isEmpty()) {
            return;
        }
        tele.line("Paste into ShotTable.POINTS (robot spots, so moving the goal keeps them right):");
        tele.add("POINTS", pointTable);
    }

    private void refreshTables() {
        latest = ShotTunerLog.latestByNominal(rows);
        pointTable = joinPoints(ShotTunerLog.pointLines(latest.values()));
    }

    /** The point(...) lines joined with commas (no String.join: Android API 26). */
    private static String joinPoints(List<String> lines) {
        StringBuilder text = new StringBuilder();
        for (String line : lines) {
            if (text.length() > 0) {
                text.append(", ");
            }
            text.append(line);
        }
        return text.toString();
    }

    /** Saved spots (where each shot left from), then the robot, which sends the frame. */
    private void drawField(Pose robotPose) {
        for (ShotTunerLog.Row row : latest.values()) {
            if (Double.isFinite(row.blueX) && Double.isFinite(row.blueY)) {
                Pose spot = Field.forAlliance(robot.alliance(), new Pose(row.blueX, row.blueY, 0));
                FieldDrawing.circle(spot.x(), spot.y(), SAVED_RADIUS_IN, SAVED_COLOR);
            }
        }
        FieldDrawing.robot(robotPose);
    }
}
