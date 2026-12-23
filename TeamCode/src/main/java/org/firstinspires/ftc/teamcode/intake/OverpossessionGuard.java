package org.firstinspires.ftc.teamcode.intake;

import java.util.function.DoubleSupplier;

/**
 * Watches stage 1's current while intaking: a 5th ball jams stage 1 and its current climbs past
 * Intake.OVERPOSSESS_AMPS. Then stage 1 runs backwards for Intake.OVERPOSSESS_EJECT_MS to spit the last ball out (stage 2
 * keeps holding the other four) and goes back to intaking, watching again (with a fresh start-up window). Holding five
 * balls is a yellow card. One guard per intake command run.
 */
final class OverpossessionGuard {

    enum Phase { INTAKE, EJECT }

    private Phase phase = Phase.INTAKE;
    private double startMs = Double.NaN;
    private double lastReadMs = Double.NEGATIVE_INFINITY;
    private double overSinceMs = Double.NaN;
    private double ejectStartMs = Double.NaN;
    private double lastAmps = Double.NaN;

    /**
     * The phase at nowMs. Stage 1's current is read (a separate hub command) at most every Intake.OVERPOSSESS_READ_MS,
     * and only while intaking past Intake.OVERPOSSESS_START_IGNORE_MS (the start-up current spike).
     */
    Phase update(double nowMs, DoubleSupplier stage1Amps) {
        if (Double.isNaN(startMs)) {
            startMs = nowMs;
        }
        switch (phase) {
            case INTAKE:
                if (!Intake.OVERPOSSESS_ENABLED || nowMs - startMs < Intake.OVERPOSSESS_START_IGNORE_MS
                        || nowMs - lastReadMs < Intake.OVERPOSSESS_READ_MS) {
                    break;
                }
                lastReadMs = nowMs;
                lastAmps = stage1Amps.getAsDouble();
                if (lastAmps > Intake.OVERPOSSESS_AMPS) {
                    if (Double.isNaN(overSinceMs)) {
                        overSinceMs = nowMs;
                    }
                    if (nowMs - overSinceMs >= Intake.OVERPOSSESS_CONFIRM_MS) {
                        phase = Phase.EJECT;
                        ejectStartMs = nowMs;
                    }
                } else {
                    overSinceMs = Double.NaN;
                }
                break;
            case EJECT:
                if (nowMs - ejectStartMs >= Intake.OVERPOSSESS_EJECT_MS) {
                    phase = Phase.INTAKE;
                    // Stage 1 starts up again: ignore its start-up spike, then watch from scratch.
                    startMs = nowMs;
                    overSinceMs = Double.NaN;
                    lastReadMs = Double.NEGATIVE_INFINITY;
                }
                break;
            default:
                break;
        }
        return phase;
    }

    Phase phase() {
        return phase;
    }

    /** The last stage 1 current read, amps (NaN before the first read). */
    double lastAmps() {
        return lastAmps;
    }
}
