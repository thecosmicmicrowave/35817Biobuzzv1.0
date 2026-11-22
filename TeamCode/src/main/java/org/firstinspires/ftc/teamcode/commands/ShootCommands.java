package org.firstinspires.ftc.teamcode.commands;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.intake.Intake;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.LongSupplier;

/** Shot sequences (spec 5.6). Only the intake is required; turret, hood and flywheel track on their own. */
@Configurable
public final class ShootCommands {

    /** True = stages run only while ready: pause on an RPM dip or aim loss. False = v1 straight feed once ready. */
    public static boolean GATE_PER_BALL = true;

    /** Pause feeding when RPM falls this far below target. */
    public static double DIP_RPM = 150;

    /** Not ready for this long in one wait (start or a pause): feed anyway, ungated, for the rest of the run (v1 behavior). */
    public static double READY_TIMEOUT_MS = 2000;

    /** A volley ends after this much actual feeding time... */
    public static double VOLLEY_FEED_MS = 1000;

    /** ...or after this long in total. Worst case with forcing: 2 s first wait + 2 s later pause + 1 s feeding. */
    public static double VOLLEY_TIMEOUT_MS = 5000;

    /** volleyFor's length in the 2 Tip auto's flower 1 drive: shoots extra long for balls still coming in, ms. */
    public static double LONG_SHOOT_MS = 2500;

    private ShootCommands() {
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
            this(robot::readyToShoot, robot::aimSettled, robot.flywheel::rpmDeficit, System::nanoTime);
        }

        /** Readiness, aim, RPM deficit and clock as suppliers (unit tests). */
        FeedGate(BooleanSupplier ready, BooleanSupplier aimSettled, DoubleSupplier rpmDeficit, LongSupplier clockNanos) {
            this.ready = ready;
            this.aimSettled = aimSettled;
            this.rpmDeficit = rpmDeficit;
            this.clockNanos = clockNanos;
        }

        void reset() {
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
                if (!feeding && (now - waitStartNanos) / 1e6 >= READY_TIMEOUT_MS) {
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
