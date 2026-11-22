package org.firstinspires.ftc.teamcode.commands;

import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;

import org.firstinspires.ftc.teamcode.vision.HiveState;
import org.firstinspires.ftc.teamcode.vision.HiveWatcher;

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
     * Waits up to timeoutMs for the hive to read want, leaving as soon as it does, then runs then (it reads want) or
     * otherwise (timed out; UNKNOWN never counts as want).
     */
    public static Command waitForStateThen(HiveWatcher hive, HiveState want, double timeoutMs, Command then,
                                           Command otherwise) {
        return sequential(
                Commands.waitUntil(() -> hive.state() == want).raceWith(Commands.waitMs(timeoutMs)),
                Commands.conditional(() -> hive.state() == want, then, otherwise));
    }
}
