package org.firstinspires.ftc.teamcode.commands;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.commands.Commands;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.HiveCell;
import org.firstinspires.ftc.teamcode.vision.FakeHiveWatcher;
import org.firstinspires.ftc.teamcode.vision.HiveState;
import org.firstinspires.ftc.teamcode.vision.HiveWatcher;
import org.firstinspires.ftc.teamcode.vision.TagReading;
import org.firstinspires.ftc.teamcode.vision.TipJudge;

import java.util.Collections;
import java.util.List;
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

    /** A watcher backed by a real visibility TipJudge on a test clock, facing cell B like the stage 2 check. */
    private static final class JudgedHive implements HiveWatcher {
        final TipJudge judge = new TipJudge(Alliance.BLUE);
        double now = 0;
        boolean streaming = true;

        void frames(int n, List<TagReading> tags) {
            frames(n, tags, true);
        }

        void frames(int n, List<TagReading> tags, boolean aimed) {
            for (int i = 0; i < n; i++) {
                now += 0.03;
                judge.frame(tags, HiveCell.B, aimed, streaming, now);
            }
        }

        @Override
        public HiveState state() {
            return judge.state(now);
        }

        @Override
        public long decisionCount() {
            return judge.decisionCount();
        }

        @Override
        public void update() {
        }

        @Override
        public void close() {
        }

        @Override
        public String problem() {
            return "";
        }
    }

    private void runCheck(HiveWatcher watcher) throws InterruptedException {
        TipCommands.waitForStateThen(watcher, HiveState.A_UP, 5, mark("made"), mark("missed")).schedule();
        Scheduler.execute();
        Thread.sleep(20);
        for (int i = 0; i < 3; i++) {
            Scheduler.execute();
        }
    }

    @Test
    public void stage2CheckBGoneWithAHealthyCameraIsMade() throws InterruptedException {
        // Frames keep arriving while the check waits (decisions made before it started do not count).
        JudgedHive judged = new JudgedHive();
        TipCommands.waitForStateThen(judged, HiveState.A_UP, 60_000, mark("made"), mark("missed")).schedule();
        Scheduler.execute();
        judged.frames(10, Collections.<TagReading>emptyList());
        for (int i = 0; i < 3; i++) {
            Scheduler.execute();
        }
        assertEquals("made", ran.toString());
    }

    @Test
    public void stage2CheckBStillVisibleIsMissed() throws InterruptedException {
        JudgedHive judged = new JudgedHive();
        judged.frames(10, Collections.singletonList(TagReading.world(38, 40, 30, 50)));
        assertEquals(HiveState.B_UP, judged.state());
        runCheck(judged);
        assertEquals("missed", ran.toString());
    }

    @Test
    public void stage2CheckCameraTroubleIsUnknownAndMissed() throws InterruptedException {
        JudgedHive judged = new JudgedHive();
        judged.streaming = false;
        judged.frames(10, Collections.<TagReading>emptyList());
        assertEquals(HiveState.UNKNOWN, judged.state());
        runCheck(judged);
        assertEquals("missed", ran.toString());
    }

    @Test
    public void stage2CheckWithNoFramesIsMissed() throws InterruptedException {
        runCheck(new JudgedHive());
        assertEquals("missed", ran.toString());
    }

    @Test
    public void aRememberedAUpFromBeforeTheCheckIsNotMade() throws InterruptedException {
        JudgedHive judged = new JudgedHive();
        judged.frames(10, Collections.<TagReading>emptyList()); // A_UP decided earlier in the auto
        judged.frames(30, Collections.<TagReading>emptyList(), false); // then nothing decisive (turret moving)
        assertEquals("latched", HiveState.A_UP, judged.state());
        runCheck(judged);
        assertEquals("stale latch = missed", "missed", ran.toString());
    }

    @Test
    public void aFreshAUpDuringTheCheckIsMade() {
        JudgedHive judged = new JudgedHive();
        judged.frames(10, Collections.<TagReading>emptyList());
        judged.frames(30, Collections.<TagReading>emptyList(), false);
        Command check = TipCommands.waitForStateThen(judged, HiveState.A_UP, 60_000, mark("made"), mark("missed"));
        check.schedule();
        Scheduler.execute();
        Scheduler.execute();
        assertEquals("latched A_UP alone does not end the wait", "", ran.toString());
        judged.frames(10, Collections.<TagReading>emptyList());
        for (int i = 0; i < 3; i++) {
            Scheduler.execute();
        }
        assertEquals("made", ran.toString());
    }

    @Test
    public void watchersWithoutADecisionCountAreAlwaysFresh() {
        assertEquals(-1, hive.decisionCount());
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
