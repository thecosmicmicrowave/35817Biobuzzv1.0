package org.firstinspires.ftc.teamcode.pedro;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import com.qualcomm.hardware.digitalchickenlabs.OctoQuad.LocalizerStatus;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.lang.reflect.Proxy;

/** The OctoQuad status wait at INIT (spec 8), against a fake OctoQuad that reports scripted statuses. */
public class SharedOctoQuadLocalizerTest {

    private static final double TIMEOUT_MS = 300;

    /** Statuses the fake reports, in order; the last one repeats. */
    private LocalizerStatus[] statuses;
    private long statusReads;

    /** Localizer reads the fake returns, in order ({crcOk 0/1, status ordinal, x mm, y mm, heading rad}); the last repeats. */
    private double[][] reads;
    private int readCount;
    /** The last setLocalizerPose the fake was given: {x mm, y mm, heading rad}. */
    private double[] lastSetPose;
    private int localizerResets;

    private double savedTimeoutMs;

    @Before
    public void setUp() {
        savedTimeoutMs = SharedOctoQuadLocalizer.RUNNING_TIMEOUT_MS;
        SharedOctoQuadLocalizer.RUNNING_TIMEOUT_MS = TIMEOUT_MS;
    }

    @After
    public void tearDown() {
        SharedOctoQuadLocalizer.RUNNING_TIMEOUT_MS = savedTimeoutMs;
    }

    private HardwareMap hardwareMap() {
        OctoQuad octoQuad = (OctoQuad) Proxy.newProxyInstance(OctoQuad.class.getClassLoader(),
                new Class<?>[] {OctoQuad.class}, (proxy, method, args) -> {
                    if (method.getName().equals("getLocalizerStatus")) {
                        return statuses[(int) Math.min(statusReads++, statuses.length - 1)];
                    }
                    if (method.getName().equals("readLocalizerDataAndAllEncoderData") && reads != null) {
                        double[] r = reads[Math.min(readCount++, reads.length - 1)];
                        OctoQuad.LocalizerDataBlock block = (OctoQuad.LocalizerDataBlock) args[0];
                        block.crcOk = r[0] != 0;
                        block.localizerStatus = LocalizerStatus.values()[(int) r[1]];
                        block.posX_mm = (short) r[2];
                        block.posY_mm = (short) r[3];
                        block.heading_rad = (float) r[4];
                    }
                    if (method.getName().equals("resetLocalizerAndCalibrateIMU")) {
                        localizerResets++;
                    }
                    if (method.getName().equals("setLocalizerPose")) {
                        lastSetPose = new double[] {(Integer) args[0], (Integer) args[1], (Float) args[2]};
                    }
                    return null;
                });
        HardwareMap hardwareMap = new HardwareMap(null, null) {
            @Override
            public <T> T get(Class<? extends T> classOrInterface, String deviceName) {
                return classOrInterface.cast(octoQuad);
            }
        };
        return hardwareMap;
    }

    private SharedOctoQuadLocalizer init() {
        return new SharedOctoQuadLocalizer(hardwareMap(), Constants.localizerConfig);
    }

    /** Expects INIT to stop with a message after the timeout; returns the message. */
    private String initFailure() {
        HardwareMap hardwareMap = hardwareMap();
        long start = System.nanoTime();
        try {
            new SharedOctoQuadLocalizer(hardwareMap, Constants.localizerConfig);
        } catch (IllegalStateException e) {
            double seconds = (System.nanoTime() - start) / 1e9;
            assertTrue("gave up after " + seconds + " s", seconds >= TIMEOUT_MS / 1000 && seconds < 2.0);
            assertTrue(e.getMessage(), e.getMessage().contains("'octoquad'"));
            return e.getMessage();
        }
        fail("INIT must stop when the localizer never reports RUNNING");
        return null;
    }

    @Test(timeout = 10000)
    public void runningAfterCalibrationFinishesInit() {
        statuses = new LocalizerStatus[] {
                LocalizerStatus.WARMING_UP_IMU, LocalizerStatus.CALIBRATING_IMU, LocalizerStatus.RUNNING};
        init();
        assertEquals(3, statusReads);
    }

    private static double[] good(double xMm, double yMm, double heading) {
        return new double[] {1, LocalizerStatus.RUNNING.ordinal(), xMm, yMm, heading};
    }

    @Test(timeout = 10000)
    public void aRestartedOctoQuadGetsTheLastGoodPoseBack() {
        statuses = new LocalizerStatus[] {LocalizerStatus.RUNNING};
        reads = new double[][] {
                good(1000, 500, 0.5),
                {1, LocalizerStatus.CALIBRATING_IMU.ordinal(), 0, 0, 0},
                good(0, 0, 0)};
        SharedOctoQuadLocalizer loc = init();
        loc.update();
        loc.update();
        assertEquals(1000 / 25.4, loc.state().pose().x(), 1e-6);
        assertEquals(500 / 25.4, loc.state().pose().y(), 1e-6);
        assertEquals(1, loc.recoveries());
        assertEquals(1000, lastSetPose[0], 1);
        assertEquals(500, lastSetPose[1], 1);
        assertEquals(0.5, lastSetPose[2], 1e-6);
    }

    @Test(timeout = 10000)
    public void aPoseJumpWithoutAStatusChangeIsARestartToo() {
        statuses = new LocalizerStatus[] {LocalizerStatus.RUNNING};
        reads = new double[][] {good(2000, 1000, 0), good(0, 0, 0)};
        SharedOctoQuadLocalizer loc = init();
        loc.update();
        assertEquals(2000 / 25.4, loc.state().pose().x(), 1e-6);
        assertEquals(1, loc.recoveries());
    }

    @Test(timeout = 10000)
    public void aLongOutageStillCatchesAnOriginPose() throws InterruptedException {
        statuses = new LocalizerStatus[] {LocalizerStatus.RUNNING};
        reads = new double[][] {good(2540, 1270, 0), {0, 0, 0, 0, 0}, good(0, 0, 0)};
        SharedOctoQuadLocalizer loc = init();
        loc.update();
        Thread.sleep((long) (SharedOctoQuadLocalizer.MAX_JUMP_WINDOW_S * 1000) + 700);
        loc.update();
        assertEquals(100, loc.state().pose().x(), 1e-6);
        assertEquals(1, loc.recoveries());
    }

    @Test(timeout = 10000)
    public void aFreshlyPoweredOctoQuadIsSetUpAndResetOnce() {
        statuses = new LocalizerStatus[] {LocalizerStatus.RUNNING};
        double[] fresh = {1, LocalizerStatus.NOT_INITIALIZED.ordinal(), 0, 0, 0};
        reads = new double[][] {good(1000, 500, 0), fresh, fresh, good(0, 0, 0)};
        SharedOctoQuadLocalizer loc = init();
        int before = localizerResets;
        loc.update();
        loc.update();
        assertEquals(before + 1, localizerResets);
        loc.update();
        assertEquals(1000 / 25.4, loc.state().pose().x(), 1e-6);
        assertEquals(1, loc.recoveries());
    }

    @Test(timeout = 10000)
    public void noGoodReadsForLostMsIsLostUntilOneComesBack() throws InterruptedException {
        double saved = SharedOctoQuadLocalizer.LOST_MS;
        SharedOctoQuadLocalizer.LOST_MS = 50;
        try {
            statuses = new LocalizerStatus[] {LocalizerStatus.RUNNING};
            reads = new double[][] {good(1000, 500, 0), {0, 0, 0, 0, 0}, {0, 0, 0, 0, 0}, good(1010, 500, 0)};
            SharedOctoQuadLocalizer loc = init();
            assertFalse(loc.lost());
            loc.update();
            Thread.sleep(80);
            loc.update();
            assertTrue(loc.lost());
            loc.update();
            assertFalse(loc.lost());
            assertEquals(0, loc.recoveries());
        } finally {
            SharedOctoQuadLocalizer.LOST_MS = saved;
        }
    }

    @Test(timeout = 10000)
    public void aPoseSetOnPurposeIsNotARestart() {
        statuses = new LocalizerStatus[] {LocalizerStatus.RUNNING};
        reads = new double[][] {good(0, 0, 0), good(80 * 25.4, 40 * 25.4, 0)};
        SharedOctoQuadLocalizer loc = init();
        loc.setPose(new com.pedropathing.math.Pose(80, 40, 0));
        loc.update();
        assertEquals(80, loc.state().pose().x(), 1e-6);
        assertEquals(40, loc.state().pose().y(), 1e-6);
        assertEquals(0, loc.recoveries());
    }

    @Test(timeout = 10000)
    public void notAnsweringStopsInitWithAReadableMessage() {
        statuses = new LocalizerStatus[] {LocalizerStatus.INVALID};
        String message = initFailure();
        assertTrue(message, message.contains("INVALID"));
        assertTrue(message, message.contains("not answering"));
    }

    @Test(timeout = 10000)
    public void calibrationThatNeverEndsSaysSo() {
        statuses = new LocalizerStatus[] {LocalizerStatus.CALIBRATING_IMU};
        String message = initFailure();
        assertTrue(message, message.contains("CALIBRATING_IMU"));
        assertTrue(message, message.contains("SharedOctoQuadLocalizer.RUNNING_TIMEOUT_MS"));
        assertTrue(message, message.contains("Panels"));
    }

    @Test(timeout = 10000)
    public void stopDuringTheWaitEndsItAtOnceAndKeepsTheInterrupt() {
        statuses = new LocalizerStatus[] {LocalizerStatus.INVALID};
        Thread.currentThread().interrupt();
        try {
            HardwareMap hardwareMap = hardwareMap();
            long start = System.nanoTime();
            new SharedOctoQuadLocalizer(hardwareMap, Constants.localizerConfig);
            double seconds = (System.nanoTime() - start) / 1e9;
            assertTrue("interrupt flag kept", Thread.currentThread().isInterrupted());
            assertTrue("returned after " + seconds + " s", seconds < 0.5);
        } finally {
            Thread.interrupted();
        }
    }
}
