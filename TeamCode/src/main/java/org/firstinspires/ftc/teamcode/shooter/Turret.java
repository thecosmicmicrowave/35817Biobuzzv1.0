package org.firstinspires.ftc.teamcode.shooter;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.teamcode.util.MathUtil;
import org.firstinspires.ftc.teamcode.util.Slew;

import java.util.function.DoubleSupplier;

import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.hardware.actuators.NextServo;
import dev.nextftc.robot.Mechanism;

/**
 * Two Axon servos turning the turret (spec 5.2). Position only: "settled" comes from a slew estimate.
 * Angles: robot frame, degrees, 0 = forward, positive = left. Mode changes are plain calls.
 */
@Configurable
public class Turret implements Mechanism {

    public static final String LEFT_SERVO = "turretLeft";
    public static final String RIGHT_SERVO = "turretRight";
    /** Servo directions, read in bindServos(): flip live during bring-up, re-init the OpMode, then copy into code. */
    public static boolean LEFT_REVERSED = false;
    public static boolean RIGHT_REVERSED = false;
    /** Below one 1 us pulse step (0.0005), so every step is sent. */
    private static final double CACHE_TOLERANCE = 0.0003;

    /** Axon pulse range, us. */
    public static double PWM_MIN_US = 500;
    public static double PWM_MAX_US = 2500;

    /** Turret angle at CENTER_POSITION: the middle of the servo travel faces the robot's back. */
    public static final double CENTER_DEG = 180.0;
    /** Servo position with the turret facing the robot's back (CENTER_DEG). From Turret Calibration. */
    public static double CENTER_POSITION = 0.5;
    /**
     * Turret degrees per 1.0 of servo position on the right half of travel (angles from 180 up through 270). Sign =
     * direction: negative = a higher servo position lowers the angle. CAD predicts about 403; checked on the robot (+403
     * turned it the wrong way). From Turret Calibration.
     */
    public static double DEG_PER_POSITION = -403.0;
    /**
     * Same, on the left half of travel (angles from 180 down through 90 and 0). The servo is not linear across its
     * travel, so one scale left one side off; Turret Calibration measures each half.
     */
    public static double LEFT_DEG_PER_POSITION = -403.0;
    /** Gap kept from each end of travel. */
    public static double LIMIT_MARGIN_DEG = 1.0;
    /** Past a limit by this much on the current side: wait at the limit instead of swinging around. */
    public static double WRAP_HYSTERESIS_DEG = 20.0;

    public static double SLEW_DEG_PER_SEC = 500;
    public static double SETTLE_TOLERANCE_DEG = 2.0;
    /** Lead the command by turret rate x this so the turret keeps up while turning. Start at 0. */
    public static double LAG_S = 0.0;
    public static double TRIM_STEP_DEG = 1.0;

    /**
     * While tracking, the servos only move once the target is this far from where they were sent, degrees. Odometry
     * noise and the robot shaking (driving, balls feeding) moved the aim a fraction of a degree every loop and the
     * turret buzzed left and right after it. Well under SETTLE_TOLERANCE_DEG so the shot is still on.
     */
    public static double TRACK_DEADBAND_DEG = 0.75;

    public enum Mode { TRACK, HOLD, RAW }

    private NextServo left;
    private NextServo right;
    private Mode mode = Mode.TRACK;
    private double trackingDeg = 0;
    private double trackingRateDegPerS = 0;
    private double holdDeg = 0;
    private DoubleSupplier rawPosition = () -> CENTER_POSITION;
    private boolean rawLeft = true;
    private boolean rawRight = true;
    private boolean leftEnabled = true;
    private boolean rightEnabled = true;
    private double trimDeg = 0;
    private double commandedDeg = 0;
    /** The angle asked for (before limits and wrapping): lets settled() see a turret held short at a limit. */
    private double requestedDeg = 0;
    /** Where the turret probably is: chases the command at SLEW_DEG_PER_SEC. */
    private final Slew estimate = new Slew(0);

    public Turret() {
        bindServos();
    }

    /** Fresh servo objects each OpMode (the SDK resets PWM ranges between OpModes). */
    public void bindServos() {
        left = new NextServo(LEFT_SERVO, CACHE_TOLERANCE,
                LEFT_REVERSED ? NextMotor.Direction.REVERSE : NextMotor.Direction.FORWARD);
        right = new NextServo(RIGHT_SERVO, CACHE_TOLERANCE,
                RIGHT_REVERSED ? NextMotor.Direction.REVERSE : NextMotor.Direction.FORWARD);
        left.setPwmRange(PWM_MIN_US, PWM_MAX_US);
        right.setPwmRange(PWM_MIN_US, PWM_MAX_US);
        leftEnabled = true;
        rightEnabled = true;
    }

    /** Known state: tracking, no trim, pointed at the back (middle of travel) now. */
    public void reset() {
        mode = Mode.TRACK;
        trimDeg = 0;
        trackingRateDegPerS = 0;
        command(CENTER_DEG);
        requestedDeg = CENTER_DEG;
        estimate.reset(commandedDeg);
    }

    @Override
    public void periodic() {
        switch (mode) {
            case TRACK:
                requestedDeg = trackingDeg + trackingRateDegPerS * LAG_S + trimDeg;
                command(deadbanded(chooseAngle(requestedDeg), commandedDeg, TRACK_DEADBAND_DEG));
                break;
            case HOLD:
                requestedDeg = holdDeg;
                command(MathUtil.clamp(holdDeg, minDeg(), maxDeg()));
                break;
            case RAW:
                double position = MathUtil.clamp(rawPosition.getAsDouble(), 0, 1);
                writePosition(position, rawLeft, rawRight);
                commandedDeg = degreesAt(position);
                requestedDeg = commandedDeg;
                break;
        }
        estimate.step(commandedDeg, SLEW_DEG_PER_SEC, System.nanoTime());
    }


    public void track() {
        mode = Mode.TRACK;
    }

    public void hold(double degrees) {
        holdDeg = degrees;
        mode = Mode.HOLD;
    }

    /** Raw servo position on both servos (tests, calibration). */
    public void raw(DoubleSupplier position) {
        raw(position, true, true);
    }

    /** Raw position on the chosen servos only; the other is disabled (no PWM) so the two cannot fight. */
    public void raw(DoubleSupplier position, boolean useLeft, boolean useRight) {
        rawPosition = position;
        rawLeft = useLeft;
        rawRight = useRight;
        mode = Mode.RAW;
    }

    /** Robot sets this every loop from the shot solution. */
    public void setTracking(double degrees, double rateDegPerS) {
        trackingDeg = degrees;
        trackingRateDegPerS = rateDegPerS;
    }

    /** Init loop only (mechanism periodic does not run before start): point at the tracking angle now. */
    public void applyTrackingNow() {
        requestedDeg = trackingDeg + trimDeg;
        command(chooseAngle(requestedDeg));
        estimate.reset(commandedDeg);
    }

    public void trim(double deltaDeg) {
        trimDeg += deltaDeg;
    }

    /** One driver trim step, TRIM_STEP_DEG; direction +1 or -1. */
    public void trimStep(int direction) {
        trim(direction * TRIM_STEP_DEG);
    }

    public void clearTrim() {
        trimDeg = 0;
    }


    /** The servos have arrived (slew estimate) and they are pointing at the requested angle (see onTarget()). */
    public boolean settled() {
        return Math.abs(commandedDeg - estimate.value()) <= SETTLE_TOLERANCE_DEG && onTarget();
    }

    /**
     * The command points at the requested angle, to within SETTLE_TOLERANCE_DEG, modulo 360. False while the
     * turret waits at a limit short of the request, or when the request is outside the travel.
     */
    public boolean onTarget() {
        return onTarget(requestedDeg, commandedDeg, SETTLE_TOLERANCE_DEG);
    }

    static boolean onTarget(double requestedDeg, double commandedDeg, double toleranceDeg) {
        return Math.abs(MathUtil.wrapDegrees(requestedDeg - commandedDeg)) <= toleranceDeg;
    }

    public double commandedDeg() {
        return commandedDeg;
    }

    public double estimatedDeg() {
        return estimate.value();
    }

    public double trimDeg() {
        return trimDeg;
    }

    public Mode mode() {
        return mode;
    }

    public double minDeg() {
        return Math.min(degreesAt(0), degreesAt(1)) + LIMIT_MARGIN_DEG;
    }

    public double maxDeg() {
        return Math.max(degreesAt(0), degreesAt(1)) - LIMIT_MARGIN_DEG;
    }

    /** Right half (180 and up) uses DEG_PER_POSITION, left half (below 180) LEFT_DEG_PER_POSITION. */
    public static double degreesAt(double position) {
        double right = CENTER_DEG + (position - CENTER_POSITION) * DEG_PER_POSITION;
        return right >= CENTER_DEG ? right : CENTER_DEG + (position - CENTER_POSITION) * LEFT_DEG_PER_POSITION;
    }

    public static double positionAt(double degrees) {
        double degPerPosition = degrees >= CENTER_DEG ? DEG_PER_POSITION : LEFT_DEG_PER_POSITION;
        return CENTER_POSITION + (degrees - CENTER_DEG) / degPerPosition;
    }

    /** Servo position with the turret facing the robot's back (the calibration's center). */
    public static double centerPosition() {
        return CENTER_POSITION;
    }

    /** One scale for both halves. */
    public static void setCalibration(double centerPosition, double degPerPosition) {
        setCalibration(centerPosition, degPerPosition, degPerPosition);
    }

    /** A new calibration, live (Turret Calibration). Copy the numbers into Turret.java. */
    public static void setCalibration(double centerPosition, double leftDegPerPosition, double rightDegPerPosition) {
        CENTER_POSITION = centerPosition;
        LEFT_DEG_PER_POSITION = leftDegPerPosition;
        DEG_PER_POSITION = rightDegPerPosition;
    }


    /** target, unless it is within deadbandDeg of current: then current (the servos stay put). */
    static double deadbanded(double target, double current, double deadbandDeg) {
        return Math.abs(target - current) < deadbandDeg ? current : target;
    }

    private double chooseAngle(double degrees) {
        return chooseAngle(degrees, commandedDeg, minDeg(), maxDeg(), WRAP_HYSTERESIS_DEG);
    }

    /**
     * Equivalent angle (+-360) inside [min, max], closest to where the turret is (current).
     * If the turret is already within hysteresis of a limit and the request is just past that limit, wait at the
     * limit instead of swinging all the way around.
     */
    static double chooseAngle(double degrees, double current, double min, double max, double hysteresis) {
        double best = Double.NaN;
        for (int k = -1; k <= 1; k++) {
            double candidate = degrees + 360.0 * k;
            if (candidate >= min && candidate <= max
                    && (Double.isNaN(best) || Math.abs(candidate - current) < Math.abs(best - current))) {
                best = candidate;
            }
        }
        for (int k = -1; k <= 1; k++) {
            double candidate = degrees + 360.0 * k;
            boolean pastMax = candidate > max && candidate <= max + hysteresis;
            boolean pastMin = candidate < min && candidate >= min - hysteresis;
            if ((pastMax && current >= max - hysteresis) || (pastMin && current <= min + hysteresis)) {
                return MathUtil.clamp(candidate, min, max);
            }
        }
        return Double.isNaN(best) ? MathUtil.clamp(degrees, min, max) : best;
    }

    private void command(double degrees) {
        commandedDeg = degrees;
        writePosition(MathUtil.clamp(positionAt(degrees), 0, 1), true, true);
    }

    /** Enable/disable only on change (each is a hub command), then send the position to the enabled servos. */
    private void writePosition(double position, boolean useLeft, boolean useRight) {
        if (useLeft != leftEnabled) {
            if (useLeft) {
                left.enable();
            } else {
                left.disable();
            }
            leftEnabled = useLeft;
        }
        if (useRight != rightEnabled) {
            if (useRight) {
                right.enable();
            } else {
                right.disable();
            }
            rightEnabled = useRight;
        }
        if (useLeft) {
            left.setPosition(position);
        }
        if (useRight) {
            right.setPosition(position);
        }
    }
}
