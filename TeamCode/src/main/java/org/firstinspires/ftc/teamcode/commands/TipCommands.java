package org.firstinspires.ftc.teamcode.commands;

import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;

import org.firstinspires.ftc.teamcode.vision.HiveState;
import org.firstinspires.ftc.teamcode.vision.HiveWatcher;

import java.util.function.BooleanSupplier;

/** Auto commands that check the hive. Tipped = B up (A starts up); UNKNOWN counts as not tipped. */
public final class TipCommands {

    private TipCommands() {
    }

    public static boolean tipped(HiveWatcher hive) {
        return hive.state() == HiveState.B_UP;
    }

    /** Ends when the hive tips or after timeoutMs, whichever is first. */
    public static Command waitUntilTipped(HiveWatcher hive, double timeoutMs) {
        return Commands.waitUntil(() -> tipped(hive)).raceWith(Commands.waitMs(timeoutMs));
    }

    /** Runs then if the hive has tipped when this starts, else otherwise. */
    public static Command ifTipped(HiveWatcher hive, Command then, Command otherwise) {
        return Commands.conditional(() -> tipped(hive), then, otherwise);
    }

    /** Waits up to timeoutMs for a tip, then runs then (tipped) or otherwise (timed out). */
    public static Command waitUntilTippedThen(HiveWatcher hive, double timeoutMs, Command then, Command otherwise) {
        return sequential(waitUntilTipped(hive, timeoutMs), ifTipped(hive, then, otherwise));
    }

    /**
     * Waits up to timeoutMs for the hive to read want from a decision made AFTER this wait started (a state remembered
     * from earlier in the auto never counts), leaving as soon as it does, then runs then (it does) or otherwise (timed
     * out; UNKNOWN never counts as want). Watchers that do not count decisions (decisionCount -1) are always fresh.
     */
    public static Command waitForStateThen(HiveWatcher hive, HiveState want, double timeoutMs, Command then,
                                           Command otherwise) {
        final long[] start = {0};
        BooleanSupplier freshWant = () -> hive.state() == want
                && (hive.decisionCount() < 0 || hive.decisionCount() > start[0]);
        return sequential(
                Commands.instant(() -> start[0] = hive.decisionCount()),
                Commands.waitUntil(() -> freshWant.getAsBoolean()).raceWith(Commands.waitMs(timeoutMs)),
                Commands.conditional(() -> freshWant.getAsBoolean(), then, otherwise));
    }
}
