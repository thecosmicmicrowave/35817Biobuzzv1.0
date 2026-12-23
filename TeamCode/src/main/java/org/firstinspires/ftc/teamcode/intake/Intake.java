package org.firstinspires.ftc.teamcode.intake;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;

import org.firstinspires.ftc.teamcode.util.MathUtil;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.units.Units;

/**
 * Two intake stages, no gate: while intaking, stage 2 runs backwards so balls wait before the shooter. Command-based:
 * its commands require it. Positive power = toward the shooter.
 */
@Configurable
public class Intake implements Mechanism {

    public static final String STAGE1 = "stage1";
    public static final String STAGE2 = "stage2";
    /** Motor sign that moves each stage toward the shooter (mounted opposite). Flip live during bring-up. */
    public static double STAGE1_SIGN = -1.0;
    public static double STAGE2_SIGN = 1.0;

    public static double STAGE1_INTAKE_POWER = 1.0;
    /** Stage 2 runs backwards while intaking so balls cannot reach the shooter. */
    public static double STAGE2_INTAKE_POWER = -1.0;
    /** Stage 1 feeds slower than stage 2 so the balls reach the flywheel spaced out. */
    public static double STAGE1_FEED_POWER = 0.7;
    public static double STAGE2_FEED_POWER = 1.0;
    public static double EJECT_POWER = -1.0;
    /** Eject pulse (teleop RB): stages eject this long... */
    public static double EJECT_PULSE_ON_MS = 150;
    /** ...then stop this long, repeating while held. Spits out one ball at a time when overpossessing. */
    public static double EJECT_PULSE_OFF_MS = 300;

    /** Reject a 5th ball while intaking (a yellow card): stage 1 current above OVERPOSSESS_AMPS = a 5th ball. */
    public static boolean OVERPOSSESS_ENABLED = true;
    /** Stage 1 current, amps, above which a 5th ball is jammed in the intake (measured on the robot). */
    public static double OVERPOSSESS_AMPS = 6;
    /** ...for at least this long, ms (a passing spike is not a ball). */
    public static double OVERPOSSESS_CONFIRM_MS = 300;
    /** Ignore the current this long after the intake starts, ms: the motor's start-up spike. */
    public static double OVERPOSSESS_START_IGNORE_MS = 300;
    /** Read stage 1's current at most this often, ms (each read is its own hub command). */
    public static double OVERPOSSESS_READ_MS = 50;
    /** Run stage 1 backwards this long to spit the 5th ball out, ms; then it goes back to intaking. */
    public static double OVERPOSSESS_EJECT_MS = 35;

    private NextMotor stage1;
    private NextMotor stage2;
    private double stage1Power = 0;
    private double stage2Power = 0;
    /** Stage 1 current source; the hub by default, swapped in tests. */
    private DoubleSupplier stage1AmpsSource = this::stage1Amps;
    /** How many 5th balls were rejected since the robot started (telemetry). */
    private int rejectedBalls = 0;

    public Intake() {
        bindMotors();
    }

    /** Makes the motors. Called once, from the constructor, as in Flywheel.bindMotors(). */
    public void bindMotors() {
        stage1 = new NextMotor(STAGE1);
        stage2 = new NextMotor(STAGE2);
    }

    /** Known state: stages off. */
    public void reset() {
        runStages(0, 0);
        stage1.update();
        stage2.update();
    }

    @Override
    public Command getDefaultCommand() {
        return stopRollers();
    }


    /**
     * Intake (stage 1 in, stage 2 backwards so the balls wait), with the 5th-ball guard: stage 1 current above
     * OVERPOSSESS_AMPS for OVERPOSSESS_CONFIRM_MS = a 5th ball -> stage 1 backwards for OVERPOSSESS_EJECT_MS (stage 2
     * keeps holding), then back to intaking. However it ends: stages off. For autonomous; teleop uses
     * intakeManual().
     */
    public Command intake() {
        return intake(true);
    }

    /** Teleop intake: stage 1 in, stage 2 holding, no 5th-ball eject (the driver decides). However it ends: stages off. */
    public Command intakeManual() {
        return intake(false);
    }

    private Command intake(boolean guarded) {
        final OverpossessionGuard[] guard = {null};
        return infinite(() -> {
            if (guard[0] == null) {
                guard[0] = new OverpossessionGuard();
            }
            OverpossessionGuard.Phase before = guard[0].phase();
            OverpossessionGuard.Phase phase = guarded
                    ? guard[0].update(System.nanoTime() / 1e6, stage1AmpsSource)
                    : OverpossessionGuard.Phase.INTAKE;
            if (phase == OverpossessionGuard.Phase.EJECT && before != OverpossessionGuard.Phase.EJECT) {
                rejectedBalls++;
            }
            if (phase == OverpossessionGuard.Phase.EJECT) {
                runStages(EJECT_POWER, STAGE2_INTAKE_POWER);
            } else {
                runStages(STAGE1_INTAKE_POWER, STAGE2_INTAKE_POWER);
            }
        }).setEnd(endCondition -> {
            guard[0] = null;
            runStages(0, 0);
        });
    }

    /** 5th balls rejected since the robot started (telemetry). */
    public int rejectedBalls() {
        return rejectedBalls;
    }

    /** Tests: where stage 1's current comes from. */
    void setStage1AmpsSource(DoubleSupplier source) {
        stage1AmpsSource = source;
    }

    public Command eject() {
        return infinite(() -> runStages(EJECT_POWER, EJECT_POWER));
    }

    /**
     * Eject in pulses while running: EJECT_PULSE_ON_MS ejecting, then EJECT_PULSE_OFF_MS stopped, starting with a
     * pulse. However it ends: stages off.
     */
    public Command ejectPulses() {
        long[] startNanos = {-1};
        return infinite(() -> {
            long now = System.nanoTime();
            if (startNanos[0] < 0) {
                startNanos[0] = now;
            }
            if (pulseOn((now - startNanos[0]) / 1e6)) {
                runStages(EJECT_POWER, EJECT_POWER);
            } else {
                runStages(0, 0);
            }
        }).setEnd(endCondition -> {
            startNanos[0] = -1;
            runStages(0, 0);
        });
    }

    /** True while the eject pulse is on, elapsedMs after the pulses started. */
    static boolean pulseOn(double elapsedMs) {
        double period = Math.max(EJECT_PULSE_ON_MS, 0) + Math.max(EJECT_PULSE_OFF_MS, 0);
        if (!(period > 0)) {
            return false;
        }
        return elapsedMs % period < EJECT_PULSE_ON_MS;
    }

    /** Default: stages off. */
    public Command stopRollers() {
        return infinite(() -> runStages(0, 0));
    }

    /** End of a shot: stages off. */
    public Command stopFeed() {
        return instant(() -> runStages(0, 0));
    }

    public Command stopIntake() {
        return instant(() -> runStages(0, 0));
    }

    /**
     * The stages push balls into the shooter while feeding is true, else they stop. However it ends (done, cancelled,
     * overridden by intake/eject, a race or deadline parent): stages off.
     */
    public Command feed(BooleanSupplier feeding) {
        return infinite(() -> {
            if (feeding.getAsBoolean()) {
                runStages(STAGE1_FEED_POWER, STAGE2_FEED_POWER);
            } else {
                runStages(0, 0);
            }
        }).setEnd(endCondition -> runStages(0, 0));
    }

    /** Raw stage powers (tests). */
    public Command manual(DoubleSupplier stage1Power, DoubleSupplier stage2Power) {
        return infinite(() -> runStages(stage1Power.getAsDouble(), stage2Power.getAsDouble()));
    }


    /** Last stage 1 power asked for, before the sign (tests, debug log). */
    public double stage1Power() {
        return stage1Power;
    }

    /** Last stage 2 power asked for, before the sign (tests, debug log). */
    public double stage2Power() {
        return stage2Power;
    }

    /** Separate hub read each call: tests only. */
    public double stage1Amps() {
        return stage1.getCurrent().into(Units.Amperes);
    }

    public double stage2Amps() {
        return stage2.getCurrent().into(Units.Amperes);
    }


    private void runStages(double stage1Power, double stage2Power) {
        this.stage1Power = stage1Power;
        this.stage2Power = stage2Power;
        stage1.setThrottle(MathUtil.safePower(stage1Power * STAGE1_SIGN));
        stage2.setThrottle(MathUtil.safePower(stage2Power * STAGE2_SIGN));
    }
}
