package org.firstinspires.ftc.teamcode.commands;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.intake.Intake;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.LongSupplier;

/** Shot sequences (spec 5.6). Only the intake is required; turret, hood and flywheel track on their own. */
@Configurable
public final class ShootCommands {

    /**
     * True = stages pause on an RPM dip or aim loss between balls (staggers the feed). False = once ready, feed straight
     * through until RT is released or the volley ends.
     */
    public static boolean GATE_PER_BALL = false;

    /** True = also wait for the turret and hood to settle before feeding. False = flywheel at speed is enough. */
    public static boolean WAIT_FOR_AIM = false;

    /** Pause feeding when RPM falls this far below target. */
    public static double DIP_RPM = 150;

    /** Not ready for this long in one wait (start or a pause): feed anyway, ungated, for the rest of the run (v1 behavior). */
    public static double READY_TIMEOUT_MS = 2000;

    /** A volley ends after this much actual feeding time... */
    public static double VOLLEY_FEED_MS = 1500;

    /** ...or after this long in total. Worst case with forcing: 2 s first wait + 2 s later pause + 1.5 s feeding. */
    public static double VOLLEY_TIMEOUT_MS = 5500;

    /** volleyFor's length in the 2 Tip auto's flower 1 drive: shoots extra long for balls still coming in, ms. */
    public static double LONG_SHOOT_MS = 2500;

    /**
     * Auto's first volley waits for the flywheel at speed and the turret and hood on target (at most this long, ms).
     * The flywheel spins up from a stop and the hood leaves its stowed spot only once the
     * match starts, so the preloads went out the moment the wheel first touched its speed, unlike teleop shots.
     */
    public static double PRELOAD_READY_TIMEOUT_MS = 1500;

    private ShootCommands() {
    }

    /** Still = slower than this, in/s (auto volleys wait for it, see settledVolley). */
    public static double STILL_SPEED_IN_PER_S = 2;
    /** Still = turning slower than this, deg/s. */
    public static double STILL_TURN_DEG_PER_S = 10;
    /** Still (and the turret and hood settled) for this long, ms, before an auto volley feeds. */
    public static double STILL_FOR_MS = 150;
    /** Longest wait for still, ms; then it shoots anyway (logged). */
    public static double STILL_TIMEOUT_MS = 1200;

    /**
     * Wait until the robot has been still (STILL_SPEED_IN_PER_S, STILL_TURN_DEG_PER_S) with the turret and hood settled
     * for STILL_FOR_MS, at most STILL_TIMEOUT_MS. A robot still shaking on its hold point drags the turret off the
     * cell while the balls go.
     */
    public static Command waitUntilStill(Robot robot) {
        final long[] stillSince = {0};
        final long[] start = {0};
        return plant(robot).then(Commands.instant(() -> {
            stillSince[0] = 0;
            start[0] = System.nanoTime();
        })).then(Commands.waitUntil(() -> {
            long now = System.nanoTime();
            Velocity v = robot.velocity();
            boolean still = isStill(v.vx, v.vy, v.omega) && robot.aimSettled();
            if (!still) {
                stillSince[0] = 0;
            } else if (stillSince[0] == 0) {
                stillSince[0] = now;
            }
            if (stillSince[0] != 0 && (now - stillSince[0]) / 1e6 >= STILL_FOR_MS) {
                return true;
            }
            if ((now - start[0]) / 1e6 >= STILL_TIMEOUT_MS) {
                RobotLog.ww("ShootCommands", "not still after %.0f ms (speed %.1f in/s, turn %.0f deg/s, aim settled %b): shooting",
                        STILL_TIMEOUT_MS, Math.hypot(v.vx, v.vy), Math.toDegrees(v.omega), robot.aimSettled());
                return true;
            }
            return false;
        }));
    }

    /**
     * Stop holding the pose: zero drive power, motors on brake (Pedro's manual mode), until the next path. On its hold
     * point the robot kept correcting its heading about 1 deg either way, 6 times a second (robot log 2026-12-04),
     * dragging the turret off the cell; braked in place it sits still and the turret does the aiming.
     */
    public static Command plant(Robot robot) {
        return Commands.instant(() -> robot.driveRobotCentric(0, 0, 0));
    }

    /** True if speed (in/s) and turn rate (rad/s) are both under the still limits. */
    static boolean isStill(double vx, double vy, double omega) {
        return Math.hypot(vx, vy) < STILL_SPEED_IN_PER_S && Math.abs(Math.toDegrees(omega)) < STILL_TURN_DEG_PER_S;
    }

    /** Auto volley: waitUntilStill, then volley(). */
    public static Command settledVolley(Robot robot) {
        return waitUntilStill(robot).then(volley(robot));
    }

    /** Auto's preload volley: wait until ready (see PRELOAD_READY_TIMEOUT_MS), then volley(). */
    public static Command preloadVolley(Robot robot) {
        return plant(robot)
                .then(Commands.waitUntil(robot::readyToShoot).raceWith(Commands.waitMs(PRELOAD_READY_TIMEOUT_MS)))
                .then(volley(robot));
    }

    /** One volley, then stages off (auto). */
    public static Command volley(Robot robot) {
        FeedGate gate = new FeedGate(robot);
        return Commands.instant(gate::reset)
                .then(robot.intake.feed(gate::feeding).until(gate::volleyDone))
                .then(robot.intake.stopFeed());
    }

    /**
     * A volley's feed gate, but it ends ms after it starts (not after VOLLEY_FEED_MS of feeding), then stages off. The
     * feed runs both stages, so balls the intake picks up meanwhile go straight to the shooter (auto, while driving).
     */
    public static Command volleyFor(Robot robot, double ms) {
        return volleyFor(robot.intake, new FeedGate(robot), ms);
    }

    /** volleyFor on this intake and gate (unit tests). */
    static Command volleyFor(Intake intake, FeedGate gate, double ms) {
        return Commands.instant(gate::reset)
                .then(intake.feed(gate::feeding).until(() -> gate.elapsedMs() >= ms))
                .then(intake.stopFeed());
    }

    /**
     * Feed while held. Bind with whileTrue(...): release cancels it, and the feed's end handler stops the stages.
     */
    public static Command whileHeld(Robot robot) {
        FeedGate gate = new FeedGate(robot);
        return Commands.instant(gate::reset).then(robot.intake.feed(gate::feeding));
    }

    /** Decides each loop whether the stages may push balls, and when a volley is done. */
    static final class FeedGate {

        private static final String TAG = "FeedGate";

        private final BooleanSupplier ready;
        private final BooleanSupplier aimSettled;
        private final DoubleSupplier rpmDeficit;
        private final LongSupplier clockNanos;
        private boolean feeding = false;
        private boolean forced = false;
        private long startNanos = 0;
        private long waitStartNanos = 0;
        private long lastNanos = 0;
        private double fedMs = 0;

        FeedGate(Robot robot) {
            this(() -> robot.flywheel.atSpeed() && (!WAIT_FOR_AIM || robot.aimSettled()), robot::aimSettled,
                    robot.flywheel::rpmDeficit, System::nanoTime);
        }

        /** Readiness, aim, RPM deficit and clock as suppliers (unit tests). */
        FeedGate(BooleanSupplier ready, BooleanSupplier aimSettled, DoubleSupplier rpmDeficit, LongSupplier clockNanos) {
            this.ready = ready;
            this.aimSettled = aimSettled;
            this.rpmDeficit = rpmDeficit;
            this.clockNanos = clockNanos;
        }

        void reset() {
            RobotLog.ii(TAG, "shot start: ready %b, rpm below target %.0f",
                    ready.getAsBoolean(), rpmDeficit.getAsDouble());
            feeding = false;
            forced = false;
            fedMs = 0;
            startNanos = clockNanos.getAsLong();
            waitStartNanos = startNanos;
            lastNanos = startNanos;
        }

        boolean feeding() {
            long now = clockNanos.getAsLong();
            if (feeding) {
                fedMs += (now - lastNanos) / 1e6;
            }
            lastNanos = now;
            if (forced) {
                feeding = true;
            } else if (!feeding) {
                feeding = ready.getAsBoolean();
                if (feeding) {
                    RobotLog.ii(TAG, "feeding after %.0f ms wait", (now - waitStartNanos) / 1e6);
                } else if ((now - waitStartNanos) / 1e6 >= READY_TIMEOUT_MS) {
                    RobotLog.ww(TAG, "not ready for %.0f ms (rpm below target %.0f, aim settled %b): forced feed",
                            READY_TIMEOUT_MS, rpmDeficit.getAsDouble(), aimSettled.getAsBoolean());
                    forced = true;
                    feeding = true;
                }
            } else if (GATE_PER_BALL && (rpmDeficit.getAsDouble() > DIP_RPM || !aimSettled.getAsBoolean())) {
                feeding = false;
                waitStartNanos = now;
            }
            return feeding;
        }

        /** Time since the last reset, ms. */
        double elapsedMs() {
            return (clockNanos.getAsLong() - startNanos) / 1e6;
        }

        boolean volleyDone() {
            return fedMs >= VOLLEY_FEED_MS || (clockNanos.getAsLong() - startNanos) / 1e6 >= VOLLEY_TIMEOUT_MS;
        }
    }
}
