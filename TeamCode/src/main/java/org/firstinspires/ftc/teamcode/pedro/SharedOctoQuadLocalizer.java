package org.firstinspires.ftc.teamcode.pedro;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.revhub.localizers.OctoQuadConfig;
import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import com.qualcomm.hardware.digitalchickenlabs.OctoQuad.EncoderDataBlock;
import com.qualcomm.hardware.digitalchickenlabs.OctoQuad.LocalizerDataBlock;
import com.qualcomm.hardware.digitalchickenlabs.OctoQuad.LocalizerStatus;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/** Pedro OctoQuad localizer. Also grab all encoder ports, same I2C read. */
@Configurable
public class SharedOctoQuadLocalizer implements Localizer {
    /** Longest wait for RUNNING after a reset (IMU warm-up and calibration); raise it in Panels, then INIT again. */
    public static double RUNNING_TIMEOUT_MS = 7000;
    /** Pause between status reads while waiting. */
    private static final long STATUS_POLL_MS = 10;

    /** No good read for this long, ms = lost (LimitedMecanum stops path driving until reads come back). */
    public static double LOST_MS = 100;

    /**
     * A good read this far from the last good pose, in, plus MAX_SPEED_IN_PER_S x the time between them, is taken as an
     * OctoQuad that restarted (its pose back at the origin), not a real move.
     */
    public static double MAX_JUMP_IN = 12;

    /** Fastest the robot can really move, in/s, for the jump check. */
    public static double MAX_SPEED_IN_PER_S = 100;

    /**
     * The jump check counts at most this long, s, of travel since the last good read: once lost the drive is stopped,
     * so a long outage must not make an origin pose look like a real move.
     */
    public static double MAX_JUMP_WINDOW_S = 0.3;

    private final LocalizerDataBlock localizer = new LocalizerDataBlock();
    private final EncoderDataBlock encoders = new EncoderDataBlock();
    public final OctoQuad octoQuad;
    private final DistanceUnit globalDistanceUnit;

    private MotionState motionState;

    private long totalReads = 0;
    private long badLocalizerReads = 0;
    private long badEncoderReads = 0;
    private int consecutiveBadReads = 0;
    private int maxConsecutiveBadReads = 0;
    private LocalizerStatus lastStatus = LocalizerStatus.INVALID;
    private long lastReadTimeNanos = 0;

    // Recovery after the OctoQuad restarts: what INIT set, the last good pose and when it was read.
    private final int xPort;
    private final int yPort;
    private final OctoQuad.EncoderDirection xDirection;
    private final OctoQuad.EncoderDirection yDirection;
    private final float ticksPerMM;
    private final float tcpOffsetXmm;
    private final float tcpOffsetYmm;
    private final float headingScalar;
    private final int velocityIntervalMs;
    private final OctoQuad.I2cRecoveryMode recoveryMode;
    private Pose lastGoodPose;
    private long lastGoodNanos = 0;
    private boolean sawNotRunning = false;
    private boolean restartSent = false;
    private long recoveries = 0;

    public SharedOctoQuadLocalizer(HardwareMap hardwareMap, OctoQuadConfig config) {
        octoQuad = hardwareMap.get(OctoQuad.class, config.name.get());

        globalDistanceUnit = config.globalDistanceUnit.get();

        xPort = config.xPodPort.get();
        yPort = config.yPodPort.get();
        xDirection = config.xPodDirection.get();
        yDirection = config.yPodDirection.get();
        double mmPerUnit = config.encoderResolutionUnit.get().toMm(1.0);
        ticksPerMM = (float) (config.ticksPerUnit.get() / mmPerUnit);
        tcpOffsetXmm = (float) -config.offsetUnits.get().toMm(config.yPodOffset.get());
        tcpOffsetYmm = (float) -config.offsetUnits.get().toMm(config.xPodOffset.get());
        headingScalar = config.headingScalar.get().floatValue();
        velocityIntervalMs = config.localizerVelocityIntervalMS.get();
        recoveryMode = config.i2cRecoveryMode.get();

        applyParameters();

        reset();

        waitUntilRunning(config.name.get());

        update();
    }

    /**
     * Wait for RUNNING after reset(), at most RUNNING_TIMEOUT_MS (spec 8). A configured OctoQuad that does not answer
     * (unplugged, wrong I2C port) never gets there: stop INIT with a message instead of hanging (Robot.initFollower
     * keeps it for Robot.initCheck(), which shows it on the Driver Station). STOP interrupts this
     * thread: keep the interrupt flag and return at once, so the OpMode ends the normal way.
     */
    private void waitUntilRunning(String name) {
        long start = System.nanoTime();
        LocalizerStatus status;
        while ((status = octoQuad.getLocalizerStatus()) != LocalizerStatus.RUNNING) {
            if (Thread.currentThread().isInterrupted()) {
                return;
            }
            if ((System.nanoTime() - start) / 1e6 >= RUNNING_TIMEOUT_MS) {
                throw new IllegalStateException("OctoQuad '" + name + "' localizer not RUNNING after "
                        + (long) RUNNING_TIMEOUT_MS + " ms (status " + status + "): " + notRunningHint(status, name));
            }
            try {
                Thread.sleep(STATUS_POLL_MS);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                return;
            }
        }
    }

    /** Ports, directions, scale, offsets and I2C recovery mode, as INIT sets them (and again after a restart). */
    private void applyParameters() {
        octoQuad.setSingleEncoderDirection(xPort, xDirection);
        octoQuad.setSingleEncoderDirection(yPort, yDirection);
        octoQuad.setAllLocalizerParameters(xPort, yPort, ticksPerMM, ticksPerMM, tcpOffsetXmm, tcpOffsetYmm,
                headingScalar, velocityIntervalMs);
        octoQuad.setI2cRecoveryMode(recoveryMode);
    }

    private static String notRunningHint(LocalizerStatus status, String name) {
        switch (status) {
            case WARMING_UP_IMU:
            case CALIBRATING_IMU:
                return "it answers but the IMU is still calibrating. Keep the robot still during INIT; if this repeats,"
                        + " raise SharedOctoQuadLocalizer.RUNNING_TIMEOUT_MS in Panels and INIT again.";
            case FAULT_NO_IMU:
                return "it reports no working IMU. Check the OctoQuad firmware.";
            default:
                return "it is not answering. Check its cable and power, the I2C port it is on, and that the robot"
                        + " configuration names it '" + name + "'.";
        }
    }

    @Override
    public void update() {
        totalReads++;
        lastReadTimeNanos = System.nanoTime();
        octoQuad.readLocalizerDataAndAllEncoderData(localizer, encoders);

        lastStatus = localizer.localizerStatus;
        boolean locValid = localizer.isDataValid();
        boolean encValid = encoders.crcOk;

        if (!locValid) {
            badLocalizerReads++;
        }
        if (!encValid) {
            badEncoderReads++;
        }
        if (!locValid || !encValid) {
            consecutiveBadReads++;
            if (consecutiveBadReads > maxConsecutiveBadReads) {
                maxConsecutiveBadReads = consecutiveBadReads;
            }
        } else {
            consecutiveBadReads = 0;
        }

        // A clean read that says not RUNNING = the OctoQuad restarted (power or cable blip) and is calibrating again.
        if (localizer.crcOk && lastStatus != LocalizerStatus.RUNNING) {
            sawNotRunning = true;
            // Fresh from power-on its localizer does not start by itself: settings back, then reset (the IMU
            // calibrates; the drive is stopped meanwhile because no good reads come).
            if (lastStatus == LocalizerStatus.NOT_INITIALIZED && !restartSent) {
                restartSent = true;
                applyParameters();
                octoQuad.resetLocalizerAndCalibrateIMU();
            }
        }
        if (!locValid) {
            return;
        }

        Pose pose = new Pose(
                globalDistanceUnit.fromMm(localizer.posX_mm),
                globalDistanceUnit.fromMm(localizer.posY_mm),
                localizer.heading_rad
        );

        // Back after a restart: its pose starts again from the origin and its INIT settings may be gone. Put the
        // settings and the last good pose back, and keep the old pose until a read from there comes in.
        restartSent = false;
        if (lastGoodPose != null && (sawNotRunning || jumped(pose, lastReadTimeNanos))) {
            sawNotRunning = false;
            recoveries++;
            applyParameters();
            octoQuad.setLocalizerPose((int) globalDistanceUnit.toMm(lastGoodPose.x()),
                    (int) globalDistanceUnit.toMm(lastGoodPose.y()), (float) lastGoodPose.heading());
            return;
        }
        sawNotRunning = false;
        lastGoodPose = pose;
        lastGoodNanos = lastReadTimeNanos;

        Velocity velocity = new Velocity(
                globalDistanceUnit.fromMm(localizer.velX_mmS),
                globalDistanceUnit.fromMm(localizer.velY_mmS),
                localizer.velHeading_radS
        );

        motionState = MotionState.ofVelocity(pose, velocity);
    }

    /** True if pose is farther from the last good pose than the robot could have moved since it was read. */
    private boolean jumped(Pose pose, long nowNanos) {
        double seconds = Math.min((nowNanos - lastGoodNanos) / 1e9, MAX_JUMP_WINDOW_S);
        double distance = Math.hypot(pose.x() - lastGoodPose.x(), pose.y() - lastGoodPose.y());
        return distance > MAX_JUMP_IN + MAX_SPEED_IN_PER_S * seconds;
    }

    /** No good read for LOST_MS: the pose is stale, so path driving must stop. */
    public boolean lost() {
        return lastGoodNanos == 0 || (System.nanoTime() - lastGoodNanos) / 1e6 > LOST_MS;
    }

    /** Times the OctoQuad came back after a restart and was given its settings and the last good pose again. */
    public long recoveries() {
        return recoveries;
    }

    /** Localizer data from last update(). */
    public LocalizerDataBlock localizerData() {
        return localizer;
    }

    /** Encoder data from last update(). Check crcOk before use. */
    public EncoderDataBlock encoderData() {
        return encoders;
    }

    public long totalReads() {
        return totalReads;
    }

    public long badLocalizerReads() {
        return badLocalizerReads;
    }

    public long badEncoderReads() {
        return badEncoderReads;
    }

    public int consecutiveBadReads() {
        return consecutiveBadReads;
    }

    public int maxConsecutiveBadReads() {
        return maxConsecutiveBadReads;
    }

    public LocalizerStatus lastStatus() {
        return lastStatus;
    }

    public long lastReadTimeNanos() {
        return lastReadTimeNanos;
    }

    @Override
    public void setPose(Pose pose) {
        octoQuad.setLocalizerPose((int) globalDistanceUnit.toMm(pose.x()), (int) globalDistanceUnit.toMm(pose.y()), (float) pose.heading());
        // A pose set on purpose is the new good pose (the next read near it is not a jump).
        lastGoodPose = pose;
        if (lastGoodNanos != 0) {
            lastGoodNanos = System.nanoTime();
        }

        if (motionState != null) {
            motionState = motionState.withPose(pose);
        } else {
            motionState = MotionState.ofVelocity(pose, Velocity.zero());
        }
    }

    @Override
    public MotionState state() {
        return motionState;
    }

    @Override
    public void reset() {
        octoQuad.resetLocalizerAndCalibrateIMU();
    }
}
