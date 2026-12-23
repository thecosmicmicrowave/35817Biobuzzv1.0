package org.firstinspires.ftc.teamcode.shooter;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.teamcode.util.MathUtil;

import java.util.function.DoubleUnaryOperator;

/**
 * Shot math, no hardware (spec 5.5). Each loop: robot state in, ShotSolution out.
 * A moving shot leads the cell by the velocity the ball will carry when it leaves the robot:
 * acceleration is estimated from loop-to-loop velocity, speed at release is predicted
 * RELEASE_LATENCY_S ahead, and braking can shrink the lead to zero but never past a stop.
 */
@Configurable
public final class ShotSolver {

    public static boolean SHOOT_ON_MOVE = true; // 2026-12-09: back on, decel only (DECEL_ONLY)

    /**
     * 2026-12-09 test: lead only while slowing down (braking seen, or the smoothed acceleration along the drive
     * direction below -DECEL_MIN_IN_S2). Steady or speeding-up driving aims straight at the cell. False = lead always.
     */
    public static boolean DECEL_ONLY = false;

    /** Slowing down faster than this, in/s^2, counts as decelerating for DECEL_ONLY. */
    public static double DECEL_MIN_IN_S2 = 20;

    /**
     * 2026-12-19 test, after Meta Infinity's 2025 code: lead = smoothed velocity x flight time to the cell from where
     * the turret is now, one pass. No acceleration, release latency, braking switch, decel gating or minimum speed:
     * each of those turned odometry noise into turret jitter. Heading leads by turn rate x SIMPLE_TURN_LEAD_S.
     * False = the full solver below.
     */
    public static boolean SIMPLE_LEAD = true;

    /** Simple lead multiplier (Meta Infinity used 1). */
    public static double SIMPLE_LEAD_GAIN = 1.0;

    /** Simple heading lead, seconds of turn rate (Meta Infinity: 0.05). */
    public static double SIMPLE_TURN_LEAD_S = 0.05;

    /** This solver leads moving shots (and SHOOT_ON_MOVE is on). Robot turns it off for auto. */
    private boolean shootOnMove = true;

    public void setShootOnMove(boolean on) {
        shootOnMove = on;
    }

    /** Aim to ball leaving the robot, seconds (feed delay + ball travel). */
    public static double RELEASE_LATENCY_S = 0.15;

    /**
     * Lead multiplier. 2026-12-02: 0.6. Lead at 1.0 overcompensated with the old (shorter, 0.43 s at 45 in) flight
     * times, and the measured times are about 40% longer, so the old lead was about 0.7 of today's full lead. Tune:
     * drive past the goal at a steady speed; misses trailing behind the drive direction = raise, misses ahead = lower.
     */
    public static double LEAD_GAIN = 0.75;

    /**
     * Weight of the newest robot-velocity sample, 0-1. Odometry velocity is noisy; times the flight time (0.6 s) every
     * 1 in/s of noise moves the aim 0.6 in, so the lead jittered the turret. Lower = smoother but later.
     */
    public static double VELOCITY_SMOOTHING = 0.25;

    /** Weight of the newest acceleration sample, 0-1. Lower = smoother but slower. */
    public static double ACCEL_SMOOTHING = 0.1; // 2026-12-02: was 0.3; acceleration from noisy velocity jittered the lead

    /**
     * Braking is seen when the raw speed is this far below the smoothed speed, in/s, for BRAKE_DETECT_LOOPS loops in a
     * row. While braking the filters follow much faster (BRAKE_*_SMOOTHING): the steady-driving smoothing lags about
     * 0.2 s, so after the robot slowed it still led by the old, higher speed and shots landed ahead of the drive
     * direction. Two loops in a row so a single noisy sample does not count. Raise if driving straight jitters.
     */
    public static double BRAKE_DETECT_IN_S = 5;
    public static int BRAKE_DETECT_LOOPS = 2;

    /** Weight of the newest velocity sample while braking, 0-1. */
    public static double BRAKE_VELOCITY_SMOOTHING = 0.8;

    /** Weight of the newest acceleration sample while braking, 0-1. */
    public static double BRAKE_ACCEL_SMOOTHING = 0.6;

    /** Acceleration estimates are clamped to this, in/s^2. */
    public static double MAX_ACCEL_IN_S2 = 500; // 2026-12-03: was 250; hard braking is faster than that

    /** Slower than this counts as standing still: no lead. */
    public static double MIN_SPEED_IN_S = 3;

    /**
     * Turning slower than this, rad/s, counts as not turning: no heading lead. Balls going through shake the robot
     * and the raw odometry turn rate spikes; times the release latency that swung the turret left and right.
     * Faster turns lead by only the part above this, so the aim does not jump 3 degrees as the rate crosses it.
     */
    public static double MIN_OMEGA_RAD_S = 0.35;

    /** Weight of the newest turret-rate sample, 0-1. */
    public static double RATE_SMOOTHING = 0.3;

    /**
     * Turret axis relative to the pose point odometry reports, inches, robot frame (+forward = intake side, +left).
     * CAD (Main Assembly (8), 2026-12-11): the 185T ring center is 0.31 in toward the intake from the drivetrain
     * center, 0 sideways. That equals the pose point only if the OctoQuad pod offsets are right: spin in place and
     * watch x/y. Not final so it can be tuned live in Panels; also used by HiveGeometry for the hive camera.
     */
    public static double TURRET_OFFSET_FORWARD_IN = 0.31;
    public static double TURRET_OFFSET_LEFT_IN = 0.0;

    private final DoubleUnaryOperator flightTimeS;
    private final ShotSolution solution = new ShotSolution();

    private boolean hasSmoothVelocity = false;
    private double smoothVx = 0;
    private double smoothVy = 0;
    private int slowerLoops = 0;
    private boolean hasLastVelocity = false;
    private double lastVx = 0;
    private double lastVy = 0;
    private double ax = 0;
    private double ay = 0;
    private boolean hasLastAngle = false;
    private double lastTurretDeg = 0;

    /** flightTimeS maps distance (inches) to ball flight time (seconds); Robot passes ShotTable::flightTimeS. */
    public ShotSolver(DoubleUnaryOperator flightTimeS) {
        this.flightTimeS = flightTimeS;
    }

    /** Forget filter history (new OpMode or pose reset). */
    public void reset() {
        hasSmoothVelocity = false;
        slowerLoops = 0;
        hasLastVelocity = false;
        hasLastAngle = false;
        ax = 0;
        ay = 0;
        solution.turretRateDegPerS = 0;
    }

    public ShotSolution solution() {
        return solution;
    }

    /**
     * One loop. Pose and velocity in the field frame (in, rad, in/s, rad/s); dtS = seconds since the previous call.
     * A non-finite input calls reset() (acceleration and turret-rate filters cleared, turret rate zeroed) and returns
     * the last solution, unchanged apart from that zero turret rate.
     */
    public ShotSolution update(double x, double y, double heading, double vx, double vy, double omega,
                               double dtS, double cellX, double cellY) {
        return update(x, y, heading, vx, vy, omega, dtS, cellX, cellY, cellX, cellY);
    }

    /**
     * As above, with the turret aimed at (aimGoalX, aimGoalY) while the shot distance (RPM, hood, flight time) is
     * measured to (cellX, cellY). Both get the same moving-shot lead.
     */
    public ShotSolution update(double x, double y, double heading, double vx, double vy, double omega,
                               double dtS, double aimGoalX, double aimGoalY, double cellX, double cellY) {
        if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(heading)
                || !Double.isFinite(vx) || !Double.isFinite(vy) || !Double.isFinite(omega)
                || !Double.isFinite(dtS) || !Double.isFinite(cellX) || !Double.isFinite(cellY)
                || !Double.isFinite(aimGoalX) || !Double.isFinite(aimGoalY)) {
            reset();
            return solution;
        }
        boolean braking = false;
        if (hasSmoothVelocity) {
            boolean slower = Math.hypot(vx, vy) < Math.hypot(smoothVx, smoothVy) - BRAKE_DETECT_IN_S;
            slowerLoops = slower ? slowerLoops + 1 : 0;
            braking = slowerLoops >= BRAKE_DETECT_LOOPS;
            double weight = braking && !SIMPLE_LEAD ? BRAKE_VELOCITY_SMOOTHING : VELOCITY_SMOOTHING;
            smoothVx += weight * (vx - smoothVx);
            smoothVy += weight * (vy - smoothVy);
        } else {
            smoothVx = vx;
            smoothVy = vy;
            hasSmoothVelocity = true;
        }
        vx = smoothVx;
        vy = smoothVy;
        estimateAcceleration(vx, vy, dtS, braking ? BRAKE_ACCEL_SMOOTHING : ACCEL_SMOOTHING);
        solution.braking = braking;

        double speed = Math.hypot(vx, vy);
        boolean decelerating = braking
                || (speed > 1e-6 && (ax * vx + ay * vy) / speed < -DECEL_MIN_IN_S2);
        boolean simple = SIMPLE_LEAD;
        boolean leading = SHOOT_ON_MOVE && shootOnMove && (simple || !DECEL_ONLY || decelerating);
        double latency = leading && !simple ? RELEASE_LATENCY_S : 0;
        double turnRate = Math.signum(omega) * Math.max(0, Math.abs(omega) - MIN_OMEGA_RAD_S); // no step at the edge
        double releaseHeading = simple
                ? heading + (leading ? omega * SIMPLE_TURN_LEAD_S : 0)
                : heading + turnRate * latency;
        double moveX = 0;
        double moveY = 0;
        double leadVx = 0;
        double leadVy = 0;
        double releaseSpeed = 0;

        if (leading && simple) {
            leadVx = vx;
            leadVy = vy;
            releaseSpeed = speed;
        } else if (leading && speed > 1e-6 && speed >= MIN_SPEED_IN_S) {
            double ux = vx / speed;
            double uy = vy / speed;
            double alongAccel = ax * ux + ay * uy;
            releaseSpeed = speed + alongAccel * latency;
            double travel;
            if (releaseSpeed <= 0) {
                travel = alongAccel < 0 ? speed * speed / (-2 * alongAccel) : 0;
                releaseSpeed = 0;
            } else {
                travel = (speed + releaseSpeed) / 2 * latency;
            }
            moveX = ux * travel;
            moveY = uy * travel;
            leadVx = ux * releaseSpeed;
            leadVy = uy * releaseSpeed;
        }

        double cos = Math.cos(releaseHeading);
        double sin = Math.sin(releaseHeading);
        double rx = x + moveX + TURRET_OFFSET_FORWARD_IN * cos - TURRET_OFFSET_LEFT_IN * sin;
        double ry = y + moveY + TURRET_OFFSET_FORWARD_IN * sin + TURRET_OFFSET_LEFT_IN * cos;

        double leadX = 0;
        double leadY = 0;
        if (simple) {
            double flight = flightTimeS.applyAsDouble(Math.hypot(cellX - rx, cellY - ry));
            leadX = leadVx * flight * SIMPLE_LEAD_GAIN;
            leadY = leadVy * flight * SIMPLE_LEAD_GAIN;
        } else {
            for (int i = 0; i < 3; i++) {
                double flight = flightTimeS.applyAsDouble(Math.hypot(cellX - leadX - rx, cellY - leadY - ry));
                leadX = leadVx * flight * LEAD_GAIN;
                leadY = leadVy * flight * LEAD_GAIN;
            }
        }
        double aimX = aimGoalX - leadX;
        double aimY = aimGoalY - leadY;

        double turretDeg = MathUtil.wrapDegrees(Math.toDegrees(Math.atan2(aimY - ry, aimX - rx) - releaseHeading));
        if (hasLastAngle && dtS > 0) {
            double rate = MathUtil.wrapDegrees(turretDeg - lastTurretDeg) / dtS;
            solution.turretRateDegPerS += RATE_SMOOTHING * (rate - solution.turretRateDegPerS);
        } else {
            solution.turretRateDegPerS = 0;
        }
        lastTurretDeg = turretDeg;
        hasLastAngle = true;

        solution.turretDeg = turretDeg;
        solution.distanceIn = Math.hypot(cellX - leadX - rx, cellY - leadY - ry);
        solution.aimX = aimX;
        solution.aimY = aimY;
        solution.releaseX = rx;
        solution.releaseY = ry;
        solution.releaseSpeed = releaseSpeed;
        return solution;
    }

    private void estimateAcceleration(double vx, double vy, double dtS, double smoothing) {
        if (hasLastVelocity && dtS > 0) {
            double rawAx = (vx - lastVx) / dtS;
            double rawAy = (vy - lastVy) / dtS;
            double magnitude = Math.hypot(rawAx, rawAy);
            if (magnitude > MAX_ACCEL_IN_S2) {
                rawAx *= MAX_ACCEL_IN_S2 / magnitude;
                rawAy *= MAX_ACCEL_IN_S2 / magnitude;
            }
            ax += smoothing * (rawAx - ax);
            ay += smoothing * (rawAy - ay);
        }
        lastVx = vx;
        lastVy = vy;
        hasLastVelocity = true;
    }
}
