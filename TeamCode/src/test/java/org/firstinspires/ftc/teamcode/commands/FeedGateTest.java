package org.firstinspires.ftc.teamcode.commands;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;

import org.firstinspires.ftc.teamcode.intake.Intake;
import org.junit.Before;
import org.junit.Test;

public class FeedGateTest {

    private static final long MS = 1_000_000L;

    private boolean ready;
    private boolean aimSettled;
    private double rpmDeficit;
    private long nowNanos;
    private ShootCommands.FeedGate gate;

    @Before
    public void setUp() {
        ShootCommands.GATE_PER_BALL = true;
        ShootCommands.DIP_RPM = 150;
        ShootCommands.READY_TIMEOUT_MS = 2000;
        ShootCommands.VOLLEY_FEED_MS = 1000;
        ShootCommands.VOLLEY_TIMEOUT_MS = 5000;
        ready = false;
        aimSettled = true;
        rpmDeficit = 0;
        nowNanos = 1000 * MS;
        gate = new ShootCommands.FeedGate(() -> ready, () -> aimSettled, () -> rpmDeficit, () -> nowNanos);
        gate.reset();
    }

    private boolean at(long ms) {
        nowNanos = 1000 * MS + ms * MS;
        return gate.feeding();
    }

    @Test
    public void waitsForReadyThenFeeds() {
        assertFalse(at(100));
        ready = true;
        assertTrue(at(400));
    }

    @Test
    public void neverReadyIsForcedAfterTheTimeout() {
        assertFalse(at(1000));
        assertFalse(at(1999));
        assertTrue(at(2000));
        rpmDeficit = 500;
        assertTrue(at(2100));
    }

    @Test
    public void dipPastTheTimeoutStillPausesOnceItWasReady() {
        ready = true;
        assertTrue(at(400));
        ready = false;
        rpmDeficit = 300;
        assertFalse(at(1500));
        assertFalse(at(2100));
        assertFalse(at(2500));
        rpmDeficit = 0;
        ready = true;
        assertTrue(at(2600));
        rpmDeficit = 300;
        ready = false;
        assertFalse(at(2700));
    }

    @Test
    public void aimLossPausesFeeding() {
        ready = true;
        assertTrue(at(400));
        aimSettled = false;
        ready = false;
        assertFalse(at(500));
        aimSettled = true;
        ready = true;
        assertTrue(at(600));
    }

    @Test
    public void aimLostForGoodAfterReadyIsForcedAfterTheTimeout() {
        ready = true;
        assertTrue(at(400));
        aimSettled = false;
        ready = false;
        assertFalse(at(500));
        assertFalse(at(2000));
        assertFalse(at(2499));
        assertTrue(at(2500));
        assertTrue(at(3000));
        assertFalse(gate.volleyDone());
        assertTrue(at(3400));
        assertTrue(gate.volleyDone());
    }

    @Test
    public void dipThatPersistsAfterReadyIsForcedAfterTheTimeout() {
        ready = true;
        assertTrue(at(400));
        ready = false;
        rpmDeficit = 300;
        assertFalse(at(500));
        assertFalse(at(2000));
        assertFalse(at(2499));
        assertTrue(at(2500));
        assertTrue(at(2600));
    }

    @Test
    public void smallDipWithinDipRpmKeepsFeeding() {
        ready = true;
        assertTrue(at(400));
        ready = false;
        rpmDeficit = 100;
        assertTrue(at(500));
    }

    @Test
    public void ungatedFeedIgnoresDipsAndAim() {
        ShootCommands.GATE_PER_BALL = false;
        ready = true;
        assertTrue(at(400));
        ready = false;
        aimSettled = false;
        rpmDeficit = 500;
        assertTrue(at(500));
    }

    @Test
    public void volleyEndsAfterFeedTimeOrTotalTimeout() {
        ready = true;
        at(0);
        at(500);
        assertFalse(gate.volleyDone());
        at(1000);
        assertTrue(gate.volleyDone());

        gate.reset();
        long volleyStart = nowNanos;
        ready = false;
        aimSettled = false;
        at(1000);
        assertFalse(gate.volleyDone());
        nowNanos = volleyStart + 4999 * MS;
        assertFalse(gate.volleyDone());
        nowNanos = volleyStart + 5000 * MS;
        assertTrue(gate.volleyDone());
    }

    @Test
    public void elapsedCountsFromTheReset() {
        nowNanos = 1000 * MS + 1234 * MS;
        assertEquals(1234, gate.elapsedMs(), 1e-9);
        gate.reset();
        assertEquals(0, gate.elapsedMs(), 1e-9);
    }

    /** volleyFor: the volley's gate, but it runs for its whole time (past VOLLEY_FEED_MS), then the stages stop. */
    @Test
    public void volleyForFeedsPastTheVolleyFeedTimeAndEndsAtItsOwnTime() {
        Scheduler.reset();
        try {
            Intake intake = new Intake();
            ShootCommands.GATE_PER_BALL = false;
            ShootCommands.VOLLEY_FEED_MS = 1000;
            ready = true;
            Command shoot = ShootCommands.volleyFor(intake, gate, 2500);
            nowNanos = 1000 * MS;
            shoot.schedule();
            for (long ms = 0; ms <= 2400; ms += 100) {
                nowNanos = 1000 * MS + ms * MS;
                Scheduler.execute();
            }
            assertTrue("still shooting at 2.4 s, past VOLLEY_FEED_MS", Scheduler.isScheduled(shoot));
            assertEquals(Intake.STAGE1_FEED_POWER, intake.stage1Power(), 1e-9);
            assertEquals(Intake.STAGE2_FEED_POWER, intake.stage2Power(), 1e-9);
            for (long ms = 2500; ms <= 2800; ms += 100) {
                nowNanos = 1000 * MS + ms * MS;
                Scheduler.execute();
            }
            assertFalse("done after 2.5 s", Scheduler.isScheduled(shoot));
            assertEquals(0, intake.stage1Power(), 1e-9);
            assertEquals(0, intake.stage2Power(), 1e-9);
        } finally {
            Scheduler.reset();
        }
    }

    @Test
    public void volleyForWaitsForReadyLikeAVolley() {
        Scheduler.reset();
        try {
            Intake intake = new Intake();
            Command shoot = ShootCommands.volleyFor(intake, gate, 2500);
            shoot.schedule();
            nowNanos = 1000 * MS + 100 * MS;
            Scheduler.execute();
            Scheduler.execute();
            assertEquals("not ready = stages off", 0, intake.stage1Power(), 1e-9);
            ready = true;
            nowNanos = 1000 * MS + 200 * MS;
            Scheduler.execute();
            assertEquals(Intake.STAGE1_FEED_POWER, intake.stage1Power(), 1e-9);
        } finally {
            Scheduler.reset();
        }
    }
}
