package org.firstinspires.ftc.teamcode.commands;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.commands.Commands;

import org.firstinspires.ftc.teamcode.vision.FakeHiveWatcher;
import org.firstinspires.ftc.teamcode.vision.HiveState;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

public class TipCommandsTest {

    private final FakeHiveWatcher hive = new FakeHiveWatcher();
    private final StringBuilder ran = new StringBuilder();

    @Before
    public void setUp() {
        Scheduler.reset();
    }

    @After
    public void tearDown() {
        Scheduler.reset();
    }

    private Command mark(String what) {
        return Commands.instant(() -> ran.append(what));
    }

    @Test
    public void onlyBUpCountsAsTipped() {
        hive.state = HiveState.B_UP;
        assertTrue(TipCommands.tipped(hive));
        hive.state = HiveState.A_UP;
        assertFalse(TipCommands.tipped(hive));
        hive.state = HiveState.UNKNOWN;
        assertFalse(TipCommands.tipped(hive));
    }

    @Test
    public void waitEndsWhenTheHiveTips() {
        Command wait = TipCommands.waitUntilTipped(hive, 60_000);
        wait.schedule();
        Scheduler.execute();
        Scheduler.execute();
        assertTrue("still waiting", Scheduler.isScheduled(wait));
        hive.state = HiveState.B_UP;
        Scheduler.execute();
        assertFalse(Scheduler.isScheduled(wait));
    }

    @Test
    public void waitEndsAtTheTimeout() throws InterruptedException {
        Command wait = TipCommands.waitUntilTipped(hive, 5);
        wait.schedule();
        Scheduler.execute();
        Thread.sleep(20);
        Scheduler.execute();
        assertFalse(Scheduler.isScheduled(wait));
    }

    @Test
    public void ifTippedPicksThenOrOtherwise() {
        hive.state = HiveState.B_UP;
        TipCommands.ifTipped(hive, mark("then"), mark("else")).schedule();
        Scheduler.execute();
        assertEquals("then", ran.toString());

        ran.setLength(0);
        hive.state = HiveState.UNKNOWN;
        TipCommands.ifTipped(hive, mark("then"), mark("else")).schedule();
        Scheduler.execute();
        assertEquals("unknown = not tipped", "else", ran.toString());
    }

    @Test
    public void waitThenBranchTakesElseAfterATimeout() throws InterruptedException {
        TipCommands.waitUntilTippedThen(hive, 5, mark("then"), mark("else")).schedule();
        Scheduler.execute();
        Thread.sleep(20);
        for (int i = 0; i < 3; i++) {
            Scheduler.execute();
        }
        assertEquals("else", ran.toString());
    }

    @Test
    public void waitForStateThenTakesThenAsSoonAsTheStateReadsWant() {
        hive.state = HiveState.B_UP;
        Command check = TipCommands.waitForStateThen(hive, HiveState.A_UP, 60_000, mark("then"), mark("else"));
        check.schedule();
        Scheduler.execute();
        Scheduler.execute();
        assertEquals("still waiting", "", ran.toString());
        hive.state = HiveState.A_UP;
        for (int i = 0; i < 3; i++) {
            Scheduler.execute();
        }
        assertEquals("then", ran.toString());
        assertFalse(Scheduler.isScheduled(check));
    }

    @Test
    public void waitForStateThenAlreadyThereTakesThen() {
        hive.state = HiveState.A_UP;
        TipCommands.waitForStateThen(hive, HiveState.A_UP, 60_000, mark("then"), mark("else")).schedule();
        for (int i = 0; i < 3; i++) {
            Scheduler.execute();
        }
        assertEquals("then", ran.toString());
    }

    @Test
    public void waitForStateThenTakesOtherwiseAtTheTimeout() throws InterruptedException {
        hive.state = HiveState.B_UP;
        Command check = TipCommands.waitForStateThen(hive, HiveState.A_UP, 5, mark("then"), mark("else"));
        check.schedule();
        Scheduler.execute();
        Thread.sleep(20);
        for (int i = 0; i < 3; i++) {
            Scheduler.execute();
        }
        assertEquals("else", ran.toString());
        assertFalse(Scheduler.isScheduled(check));
    }

    @Test
    public void waitForStateThenUnknownCountsAsOtherwise() throws InterruptedException {
        hive.state = HiveState.UNKNOWN;
        TipCommands.waitForStateThen(hive, HiveState.A_UP, 5, mark("then"), mark("else")).schedule();
        Scheduler.execute();
        Thread.sleep(20);
        for (int i = 0; i < 3; i++) {
            Scheduler.execute();
        }
        assertEquals("unknown = otherwise", "else", ran.toString());
    }

    @Test
    public void waitForStateThenWorksForBUpToo() {
        hive.state = HiveState.A_UP;
        TipCommands.waitForStateThen(hive, HiveState.B_UP, 60_000, mark("then"), mark("else")).schedule();
        Scheduler.execute();
        hive.state = HiveState.B_UP;
        for (int i = 0; i < 3; i++) {
            Scheduler.execute();
        }
        assertEquals("then", ran.toString());
    }

    @Test
    public void waitThenBranchTakesThenOnATip() {
        TipCommands.waitUntilTippedThen(hive, 60_000, mark("then"), mark("else")).schedule();
        Scheduler.execute();
        hive.state = HiveState.B_UP;
        for (int i = 0; i < 3; i++) {
            Scheduler.execute();
        }
        assertEquals("then", ran.toString());
    }
}
