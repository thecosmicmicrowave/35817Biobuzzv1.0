package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.pedro.SharedOctoQuadLocalizer;

import java.util.Locale;

/**
 * Keeps a drive-until loop in a tuner from driving forever: STOP ends it, and so do failed OctoQuad reads in a row (a
 * loop that waits for the pose to reach a distance never ends if the pose stops updating). Also shows the pose, bad read
 * count and pod ticks on the Driver Station and in the robot log.
 */
final class TunerGuard {
    /** Stop at once after this many failed OctoQuad reads in a row: the pose is frozen while the robot drives on. */
    static int MAX_CONSECUTIVE_BAD_READS = 5;

    private final LinearOpMode opMode;
    private final Localizer localizer;
    private final Drivetrain drivetrain;
    private final String name;
    private final long startNanos = System.nanoTime();
    private int loops = 0;

    TunerGuard(LinearOpMode opMode, Localizer localizer, Drivetrain drivetrain, String name) {
        this.opMode = opMode;
        this.localizer = localizer;
        this.drivetrain = drivetrain;
        this.name = name;
    }

    /** Call once per loop, after localizer.update(). Stops the robot and throws on STOP or a frozen pose. */
    void check() throws InterruptedException {
        loops++;
        double seconds = (System.nanoTime() - startNanos) / 1e9;
        String status = status(seconds);
        if (loops % 10 == 0) {
            opMode.telemetry.addLine(status);
            opMode.telemetry.update();
            RobotLog.ii("TunerGuard", status);
        }
        if (opMode.isStopRequested()) {
            drivetrain.stop();
            throw new InterruptedException(name + " stopped");
        }
        if (localizer instanceof SharedOctoQuadLocalizer
                && ((SharedOctoQuadLocalizer) localizer).consecutiveBadReads() >= MAX_CONSECUTIVE_BAD_READS) {
            drivetrain.stop();
            RobotLog.ee("TunerGuard", "pose frozen: " + status);
            throw new IllegalStateException(name + ": " + MAX_CONSECUTIVE_BAD_READS
                    + " OctoQuad reads failed in a row, so the pose stopped updating; robot stopped. " + status);
        }
    }

    private String status(double seconds) {
        Pose pose = localizer.pose();
        String text = String.format(Locale.US, "%s %.1f s, %d loops, pose x %.1f y %.1f h %.1f deg",
                name, seconds, loops, pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        if (localizer instanceof SharedOctoQuadLocalizer) {
            SharedOctoQuadLocalizer octo = (SharedOctoQuadLocalizer) localizer;
            int[] ticks = octo.encoderData().positions;
            text += String.format(Locale.US, ", OctoQuad bad reads %d of %d (status %s), pod ticks port0 %d port1 %d",
                    octo.badLocalizerReads(), octo.totalReads(), octo.lastStatus(), ticks[0], ticks[1]);
        }
        return text;
    }
}
