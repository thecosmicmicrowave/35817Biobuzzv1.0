package org.firstinspires.ftc.teamcode.vision;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

/**
 * Limelight detection angles to a ball centre on the field. The ray from the lens is (1, -tan tx, tan ty) in the
 * camera frame (x forward, y left, z up; Limelight tx is + right, ty + up), pitched down CAM_PITCH_DOWN_DEG, and
 * stops where it reaches the ball-centre height BALL_RADIUS_IN above the floor. Camera numbers are from the CAD.
 */
@Configurable
public final class BallGeometry {

    /** Lens ahead of the robot centre, inches. */
    public static double CAM_FORWARD_IN = 5.57;
    /** Lens left of the robot centre, inches. */
    public static double CAM_LEFT_IN = 0;
    /** Lens above the floor, inches. */
    public static double CAM_HEIGHT_IN = 7.97;
    /** Lens tilt below horizontal, degrees. Calibrated on the robot 2026-11-21 (ball 24 in from the bumper); CAD said 11. */
    public static double CAM_PITCH_DOWN_DEG = 15.08;
    /** Pollen radius (CAD), inches. */
    public static double BALL_RADIUS_IN = 1.4;
    /** Nectar (red_nectar / blue_nectar) radius, inches: 3.6 in across. Placed with this, avoided by the planner. */
    public static double NECTAR_RADIUS_IN = 1.8;
    /** Balls farther than this from the lens (on the floor) are ignored: small angle errors grow with range. */
    public static double MAX_RANGE_IN = 50;

    /** The ray must point at least this far below level, as the sine of the angle (about 1 deg). */
    private static final double MIN_DOWN = Math.sin(Math.toRadians(1));

    private BallGeometry() {
    }

    /**
     * Calibration: the CAM_PITCH_DOWN_DEG that puts a ball seen at tyDeg (straight ahead, tx about 0) at
     * lensForwardIn ahead of the lens on the floor. For tx = 0 the ray is exactly pitch - ty below level, so
     * pitch = atan((CAM_HEIGHT_IN - BALL_RADIUS_IN) / lensForwardIn) + ty.
     */
    public static double pitchForDistance(double tyDeg, double lensForwardIn) {
        return Math.toDegrees(Math.atan2(CAM_HEIGHT_IN - BALL_RADIUS_IN, lensForwardIn)) + tyDeg;
    }

    /** The pollen centre on the field, or null when the ray does not come down to the ball in range. */
    public static FloorBall toField(double txDeg, double tyDeg, Pose robot) {
        return toField(txDeg, tyDeg, robot, BALL_RADIUS_IN);
    }

    /**
     * The centre of a ball of this radius (inches; its centre is that high above the floor) on the field, or null
     * when the ray does not come down to it in range.
     */
    public static FloorBall toField(double txDeg, double tyDeg, Pose robot, double radiusIn) {
        if (!Double.isFinite(txDeg) || !Double.isFinite(tyDeg)) {
            return null;
        }
        double pitch = Math.toRadians(CAM_PITCH_DOWN_DEG);
        double tanX = Math.tan(Math.toRadians(txDeg));
        double tanY = Math.tan(Math.toRadians(tyDeg));
        double dx = Math.cos(pitch) + tanY * Math.sin(pitch);
        double dy = -tanX;
        double dz = -Math.sin(pitch) + tanY * Math.cos(pitch);
        double length = Math.sqrt(dx * dx + dy * dy + dz * dz);
        if (-dz / length <= MIN_DOWN) {
            return null;
        }
        double scale = (CAM_HEIGHT_IN - radiusIn) / -dz;
        double forward = scale * dx;
        double left = scale * dy;
        if (Math.hypot(forward, left) > MAX_RANGE_IN) {
            return null;
        }
        double bx = CAM_FORWARD_IN + forward;
        double by = CAM_LEFT_IN + left;
        double c = Math.cos(robot.heading());
        double s = Math.sin(robot.heading());
        return new FloorBall(robot.x() + bx * c - by * s, robot.y() + bx * s + by * c);
    }

    /**
     * The inverse of toField: the {tx, ty} degrees the camera on a robot at this pose sees the ball centre at, or null
     * when the ball is not in front of the lens. No field-of-view or range check (the sim's fake camera does those).
     */
    public static double[] toAngles(FloorBall ball, Pose robot) {
        return toAngles(ball, robot, BALL_RADIUS_IN);
    }

    /** toAngles for a ball of this radius, inches (its centre that high above the floor). */
    public static double[] toAngles(FloorBall ball, Pose robot, double radiusIn) {
        double c = Math.cos(robot.heading());
        double s = Math.sin(robot.heading());
        double dx = ball.x - robot.x();
        double dy = ball.y - robot.y();
        double forward = dx * c + dy * s - CAM_FORWARD_IN;
        double left = -dx * s + dy * c - CAM_LEFT_IN;
        double down = CAM_HEIGHT_IN - radiusIn;
        double pitch = Math.toRadians(CAM_PITCH_DOWN_DEG);
        // The ray (forward, left, -down) in the camera frame: x along the lens axis, z up.
        double cx = forward * Math.cos(pitch) + down * Math.sin(pitch);
        double cz = forward * Math.sin(pitch) - down * Math.cos(pitch);
        if (cx <= 1e-9) {
            return null;
        }
        return new double[] {Math.toDegrees(Math.atan(-left / cx)), Math.toDegrees(Math.atan(cz / cx))};
    }
}
