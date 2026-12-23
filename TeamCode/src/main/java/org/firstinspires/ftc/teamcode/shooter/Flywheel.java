package org.firstinspires.ftc.teamcode.shooter;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.teamcode.pedro.SharedOctoQuadLocalizer;
import org.firstinspires.ftc.teamcode.util.Battery;
import org.firstinspires.ftc.teamcode.util.MathUtil;

import java.util.function.DoubleSupplier;

import dev.nextftc.control.filters.Debouncer;
import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.units.Units;

/**
 * Two motors on one flywheel; speed from the encoder in motor 1's hub port (part of the hub bulk read, so it adds no
 * I2C traffic to the OctoQuad).
 * Speed control runs in periodic(). Mode changes are plain calls (wrap in Commands.instant at the call site).
 */
@Configurable
public class Flywheel implements Mechanism {

    public static final String MOTOR_1 = "flywheel";
    public static final String MOTOR_2 = "flywheel2";
    /**
     * Motor directions: positive power = the shooting direction (the motors' own backward direction, so motor 1 is
     * reversed). Flip live during bring-up (Hardware Test), then copy into code.
     */
    public static boolean MOTOR_1_REVERSED = false;
    public static boolean MOTOR_2_REVERSED = true;
    /** Both motors drive the flywheel. Set false in Panels only to run motor 1 alone. */
    public static boolean USE_MOTOR_2 = true;

    public static final double COUNTS_PER_REV = 28.0;
    /** Flip if RPM reads negative while shooting. */
    public static boolean ENCODER_REVERSED = true;

    public static double KS_VOLTS = 3.0481;
    public static double KV_VOLTS_PER_RPM = 0.0034654;
    public static double KP_VOLTS_PER_RPM = 0.04; // 2026-12-10: was 0.02; volley dips ~90 -> ~55 RPM, recovery ~600 -> ~450 ms
    /**
     * Integral gain, volts per RPM-second. Without it the wheel settled 100-150 RPM low on a drained battery and above
     * target on a fresh one: the feedforward only fits one battery voltage. 0 = off.
     */
    public static double KI_VOLTS = 0.01;
    public static double KD_VOLTS = 0.0;
    public static double I_MAX_VOLTS = 1.5;
    /**
     * The integral only adds up while the error is under this, RPM (it holds its value outside). 2026-12-10: a ball's
     * dip wound it up, the wheel ran past target after recovering and the middle balls of a volley went long.
     * 0 = always adds up (old behavior).
     */
    public static double I_ZONE_RPM = 80;
    /**
     * Further below target than this = full power. Full power stops this far short so the wheel's momentum carries it
     * the rest of the way instead of past the target (100 overshot by 100-200 RPM).
     */
    public static double BANG_BANG_RPM = 250;
    /**
     * "Full power" below target, as volts: the same push on any battery (power = this / battery, at most 1). A fresh
     * 13+ V battery at power 1 spun up harder and overshot further.
     */
    public static double BANG_BANG_VOLTS = 12.0;
    public static double RPM_TOLERANCE = 60;
    public static double AT_SPEED_DEBOUNCE_S = 0.1;
    public static double IDLE_RPM = 1000;

    private static final double POWER_CACHE_TOLERANCE = 0.002;

    public enum Mode { OFF, IDLE, ARMED, FIXED, RAW }

    private NextMotor motor1;
    private NextMotor motor2;
    private final Battery battery;
    private final Debouncer atSpeedDebouncer =
            new Debouncer(AT_SPEED_DEBOUNCE_S, Debouncer.DebounceType.RISING);

    /** Motor 1's hub encoder as RPM, before ENCODER_REVERSED. Package-private so unit tests can run without hardware. */
    DoubleSupplier encoderRpm = () -> motor1.getEncoderVelocity().into(Units.RotationsPerMinute);
    private SharedOctoQuadLocalizer octoQuad;
    private long badReadsAtStart = 0;

    private Mode mode = Mode.OFF;
    private double trackingRpm = 0;
    private DoubleSupplier fixedRpm = () -> 0;
    private double raw1 = 0;
    private double raw2 = 0;

    private double targetRpm = 0;
    private double rpm = 0;
    private boolean atSpeed = false;
    private double integral = 0;
    private double lastError = 0;
    private long lastNanos = 0;

    public Flywheel(Battery battery) {
        this.battery = battery;
        bindMotors();
    }

    /**
     * Makes the motors. Called once, from the constructor: the Robot keeps them for the app session (see
     * Robot.bindHardware), so their first-use setup reaches the hub only in the first OpMode.
     */
    public void bindMotors() {
        motor1 = new NextMotor(MOTOR_1, Units.Rotations.of(1.0 / COUNTS_PER_REV), POWER_CACHE_TOLERANCE);
        motor2 = new NextMotor(MOTOR_2, Units.Rotations.of(1.0 / COUNTS_PER_REV), POWER_CACHE_TOLERANCE);
        motor1.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.FLOAT);
        motor2.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.FLOAT);
    }

    /**
     * Call each OpMode after the follower exists. Only for badReads(): the flywheel speed comes from the hub, but the
     * OctoQuad bad read count is still shown with the flywheel.
     */
    public void useOctoQuad(SharedOctoQuadLocalizer localizer) {
        octoQuad = localizer;
        badReadsAtStart = localizer == null ? 0 : localizer.badEncoderReads();
        rpm = 0;
    }

    /** Known state for a new OpMode: off, controller cleared. */
    public void reset() {
        mode = Mode.OFF;
        trackingRpm = 0;
        raw1 = 0;
        raw2 = 0;
        targetRpm = 0;
        integral = 0;
        lastError = 0;
        lastNanos = 0;
        badReadsAtStart = octoQuad == null ? 0 : octoQuad.badEncoderReads();
        atSpeed = false;
        atSpeedDebouncer.calculate(false);
        writePowers(0, 0);
        motor1.update();
        motor2.update();
    }

    @Override
    public void periodic() {
        readRpm();
        long now = System.nanoTime();
        double dt = lastNanos == 0 ? 0 : Math.min((now - lastNanos) / 1e9, 0.1);
        lastNanos = now;

        if (mode == Mode.RAW) {
            targetRpm = 0;
            writePowers(raw1, raw2);
        } else {
            targetRpm = finiteOrZero(targetFor(mode));
            double power = controlPower(dt);
            writePowers(power, USE_MOTOR_2 ? power : 0);
        }
        atSpeedDebouncer.setDebounceTimeSeconds(AT_SPEED_DEBOUNCE_S);
        atSpeed = atSpeedDebouncer.calculate(targetRpm > 0 && Math.abs(rpm - targetRpm) <= RPM_TOLERANCE);
    }


    public void off() {
        mode = Mode.OFF;
    }

    public void idle() {
        mode = Mode.IDLE;
    }

    /** Track the RPM Robot sets from the shot solution every loop. */
    public void arm() {
        mode = Mode.ARMED;
    }

    public void toggleArmed() {
        mode = mode == Mode.ARMED ? Mode.IDLE : Mode.ARMED;
    }

    /** Hold a supplied RPM (tuning). */
    public void fixed(DoubleSupplier rpmSupplier) {
        fixedRpm = rpmSupplier;
        mode = Mode.FIXED;
    }

    /** Raw powers per motor, no speed control (tests). Ignores USE_MOTOR_2 so each motor can be checked alone. */
    public void raw(double power1, double power2) {
        raw1 = power1;
        raw2 = power2;
        mode = Mode.RAW;
    }

    /** Robot sets this every loop from the shot solution; used while ARMED. */
    public void setTrackingRpm(double rpmValue) {
        trackingRpm = rpmValue;
    }


    public Mode mode() {
        return mode;
    }

    public boolean isArmed() {
        return mode == Mode.ARMED;
    }

    public double rpm() {
        return rpm;
    }

    public double targetRpm() {
        return targetRpm;
    }

    public boolean atSpeed() {
        return atSpeed;
    }

    /** How far below target, RPM (negative = above target). */
    public double rpmDeficit() {
        return targetRpm - rpm;
    }

    public double power() {
        return motor1.getThrottle();
    }

    /** OctoQuad reads with a bad checksum since useOctoQuad() or reset() (diagnostics; the flywheel no longer uses them). */
    public int badReads() {
        return octoQuad == null ? 0 : (int) (octoQuad.badEncoderReads() - badReadsAtStart);
    }

    /** Whether motor 2 runs with motor 1 (USE_MOTOR_2). The Flywheel Tuner drives the motors the same way. */
    public static boolean usesMotor2() {
        return USE_MOTOR_2;
    }

    /** Separate hub read each call: tests only, never in the match loop. */
    public double motor1Amps() {
        return motor1.getCurrent().into(Units.Amperes);
    }

    public double motor2Amps() {
        return motor2.getCurrent().into(Units.Amperes);
    }


    private double targetFor(Mode current) {
        switch (current) {
            case IDLE:
                return IDLE_RPM;
            case ARMED:
                return trackingRpm;
            case FIXED:
                return Math.max(0, fixedRpm.getAsDouble());
            default:
                return 0;
        }
    }

    /** A NaN or infinite target (bad supplier or table value) counts as no target: 0 clears the integral and last error. */
    private static double finiteOrZero(double rpm) {
        return Double.isFinite(rpm) ? rpm : 0;
    }

    /** Full power far below target; else volts feedforward + PID divided by battery volts. */
    private double controlPower(double dt) {
        if (targetRpm <= 0) {
            integral = 0;
            lastError = 0;
            return 0;
        }
        double error = targetRpm - rpm;
        if (error > BANG_BANG_RPM) {
            integral = 0;
            lastError = error;
            return MathUtil.clamp(BANG_BANG_VOLTS / Math.max(battery.volts(), 6.0), 0, 1);
        }
        if (I_ZONE_RPM <= 0 || Math.abs(error) < I_ZONE_RPM) {
            integral += error * dt;
        }
        if (KI_VOLTS > 0) {
            double maxIntegral = I_MAX_VOLTS / KI_VOLTS;
            integral = MathUtil.clamp(integral, -maxIntegral, maxIntegral);
        }
        double derivative = dt > 0 ? (error - lastError) / dt : 0;
        lastError = error;
        double volts = KS_VOLTS + KV_VOLTS_PER_RPM * targetRpm + KP_VOLTS_PER_RPM * error
                + KI_VOLTS * integral + KD_VOLTS * derivative;
        return MathUtil.clamp(volts / Math.max(battery.volts(), 6.0), 0, 1);
    }

    private void writePowers(double power1, double power2) {
        motor1.setThrottle(MathUtil.safePower(power1) * (MOTOR_1_REVERSED ? -1 : 1));
        motor2.setThrottle(MathUtil.safePower(power2) * (MOTOR_2_REVERSED ? -1 : 1));
    }

    /** Motor 1's hub encoder, counts per second as RPM (bulk read; no OctoQuad traffic). */
    private void readRpm() {
        rpm = encoderRpm.getAsDouble() * (ENCODER_REVERSED ? -1 : 1);
    }
}
