package org.firstinspires.ftc.teamcode.opmodes.tests;

import com.pedropathing.ivy.commands.Commands;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.shooter.Turret;
import org.firstinspires.ftc.teamcode.util.RobotTelemetry;

import java.util.Locale;

import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;

/**
 * Points the turret at fixed robot-relative angles with the current Turret numbers, to check by eye that it really
 * points where the code says. Never drives. Gamepad 1:
 *   dpad up = forward (0 deg, reached through the left half of travel)
 *   Y = forward the other way (360 deg, reached through the right half)
 *   dpad down = backward (180)   dpad left = left (90)   dpad right = right (270)
 *   bumpers = nudge the held angle -5 / +5 deg
 * Both forwards should point the same way: if one is off, that half's scale (LEFT_DEG_PER_POSITION or
 * DEG_PER_POSITION) is wrong.
 */
@NextTeleop(name = "Turret Angle Test", group = "test")
public class TurretAngleTest extends NextOpMode {

    private static final double NUDGE_DEG = 5;

    private final Robot robot;
    private final RobotTelemetry tele;
    private final CommandGamepad pad;
    private double heldDeg = Turret.CENTER_DEG;

    public TurretAngleTest(Robot robot) {
        super(robot, BulkReadHook.INSTANCE, robot.initCheck());
        this.robot = robot;
        tele = new RobotTelemetry(telemetry);
        robot.bindHardware(hardwareMap);
        robot.initFollower(hardwareMap, Field.startPose(robot.alliance()));

        pad = new CommandGamepad(gamepad1);
        pad.dpadUp().onTrue(Commands.instant(() -> point(0)));
        pad.y().onTrue(Commands.instant(() -> point(360)));
        pad.dpadDown().onTrue(Commands.instant(() -> point(180)));
        pad.dpadLeft().onTrue(Commands.instant(() -> point(90)));
        pad.dpadRight().onTrue(Commands.instant(() -> point(270)));
        pad.leftBumper().onTrue(Commands.instant(() -> point(heldDeg - NUDGE_DEG)));
        pad.rightBumper().onTrue(Commands.instant(() -> point(heldDeg + NUDGE_DEG)));
    }

    private void point(double degrees) {
        heldDeg = degrees;
        robot.turret.hold(degrees);
    }

    @Override
    public void start() {
        robot.reset();
        point(Turret.CENTER_DEG);
    }

    @Override
    public void periodic() {
        if (!tele.beginFrame()) {
            return;
        }
        tele.line("dpad up = forward 0 (left half)   Y = forward 360 (right half)");
        tele.line("dpad down = back 180   dpad left = left 90   dpad right = right 270   bumpers = -/+5 deg");
        tele.add("held", String.format(Locale.US, "%.1f deg", heldDeg));
        tele.add("commanded", String.format(Locale.US, "%.1f deg   servo %.4f", robot.turret.commandedDeg(),
                Turret.positionAt(robot.turret.commandedDeg())));
        tele.add("travel", String.format(Locale.US, "%.1f to %.1f deg", robot.turret.minDeg(), robot.turret.maxDeg()));
        tele.add("scales", String.format(Locale.US, "left %.1f   right %.1f   center %.4f",
                Turret.LEFT_DEG_PER_POSITION, Turret.DEG_PER_POSITION, Turret.centerPosition()));
        tele.endFrame();
    }
}
