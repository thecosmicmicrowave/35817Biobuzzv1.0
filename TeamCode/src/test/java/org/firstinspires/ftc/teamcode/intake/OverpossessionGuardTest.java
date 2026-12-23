package org.firstinspires.ftc.teamcode.intake;

import static org.junit.Assert.assertEquals;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

public class OverpossessionGuardTest {

    private boolean savedEnabled;
    private double savedAmps;
    private double savedConfirm;
    private double savedIgnore;
    private double savedRead;
    private double savedEject;
    private double amps;
    private int reads;

    @Before
    public void setUp() {
        savedEnabled = Intake.OVERPOSSESS_ENABLED;
        savedAmps = Intake.OVERPOSSESS_AMPS;
        savedConfirm = Intake.OVERPOSSESS_CONFIRM_MS;
        savedIgnore = Intake.OVERPOSSESS_START_IGNORE_MS;
        savedRead = Intake.OVERPOSSESS_READ_MS;
        savedEject = Intake.OVERPOSSESS_EJECT_MS;
        Intake.OVERPOSSESS_ENABLED = true;
        Intake.OVERPOSSESS_AMPS = 4.5;
        Intake.OVERPOSSESS_CONFIRM_MS = 100;
        Intake.OVERPOSSESS_START_IGNORE_MS = 300;
        Intake.OVERPOSSESS_READ_MS = 50;
        Intake.OVERPOSSESS_EJECT_MS = 50;
        amps = 1.0;
        reads = 0;
    }

    @After
    public void tearDown() {
        Intake.OVERPOSSESS_ENABLED = savedEnabled;
        Intake.OVERPOSSESS_AMPS = savedAmps;
        Intake.OVERPOSSESS_CONFIRM_MS = savedConfirm;
        Intake.OVERPOSSESS_START_IGNORE_MS = savedIgnore;
        Intake.OVERPOSSESS_READ_MS = savedRead;
        Intake.OVERPOSSESS_EJECT_MS = savedEject;
    }

    private OverpossessionGuard.Phase run(OverpossessionGuard guard, double fromMs, double toMs) {
        OverpossessionGuard.Phase phase = guard.phase();
        for (double t = fromMs; t <= toMs; t += 10) {
            phase = guard.update(t, () -> {
                reads++;
                return amps;
            });
        }
        return phase;
    }

    @Test
    public void normalIntakingStaysIntaking() {
        OverpossessionGuard guard = new OverpossessionGuard();
        assertEquals(OverpossessionGuard.Phase.INTAKE, run(guard, 0, 3000));
    }

    @Test
    public void theStartUpSpikeIsIgnored() {
        OverpossessionGuard guard = new OverpossessionGuard();
        amps = 8;
        assertEquals(OverpossessionGuard.Phase.INTAKE, run(guard, 0, 290));
        assertEquals(0, reads);
    }

    @Test
    public void aShortSpikeIsNotAFifthBall() {
        OverpossessionGuard guard = new OverpossessionGuard();
        run(guard, 0, 500);
        amps = 6;
        run(guard, 510, 560);
        amps = 1;
        assertEquals(OverpossessionGuard.Phase.INTAKE, run(guard, 570, 1500));
    }

    @Test
    public void highCurrentForTheConfirmTimeEjectsBrieflyThenIntakesAgain() {
        OverpossessionGuard guard = new OverpossessionGuard();
        run(guard, 0, 500);
        amps = 5;
        // Over at the 550 read, confirmed (100 ms) at the 650 read.
        assertEquals(OverpossessionGuard.Phase.EJECT, run(guard, 510, 660));
        amps = 1;
        assertEquals("still ejecting within 50 ms", OverpossessionGuard.Phase.EJECT, run(guard, 670, 690));
        assertEquals("back to intaking after 50 ms", OverpossessionGuard.Phase.INTAKE, run(guard, 700, 1500));
    }

    @Test
    public void afterAnEjectItWatchesAgainWithAFreshStartUpWindow() {
        OverpossessionGuard guard = new OverpossessionGuard();
        run(guard, 0, 500);
        amps = 5;
        run(guard, 510, 690); // ejects at 650
        assertEquals("start-up spike after the eject is ignored", OverpossessionGuard.Phase.INTAKE,
                run(guard, 700, 990)); // intaking again from 700, ignoring until 1000
        assertEquals("still over after the window: ejects again", OverpossessionGuard.Phase.EJECT,
                run(guard, 1000, 1100));
    }

    @Test
    public void exactlyTheThresholdIsNotOver() {
        OverpossessionGuard guard = new OverpossessionGuard();
        amps = 4.5;
        assertEquals(OverpossessionGuard.Phase.INTAKE, run(guard, 0, 2000));
    }

    @Test
    public void readsAreRateLimited() {
        OverpossessionGuard guard = new OverpossessionGuard();
        run(guard, 0, 1300);
        // Reads start at 300 ms, then every 50 ms: 300, 350, ..., 1300 = 21 reads (not one per 10 ms loop).
        assertEquals(21, reads);
    }

    @Test
    public void disabledNeverEjects() {
        Intake.OVERPOSSESS_ENABLED = false;
        OverpossessionGuard guard = new OverpossessionGuard();
        amps = 9;
        assertEquals(OverpossessionGuard.Phase.INTAKE, run(guard, 0, 3000));
        assertEquals(0, reads);
    }
}
