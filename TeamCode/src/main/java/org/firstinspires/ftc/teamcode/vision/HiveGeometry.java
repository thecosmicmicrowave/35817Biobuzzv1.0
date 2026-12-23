package org.firstinspires.ftc.teamcode.vision;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.teamcode.shooter.ShotSolver;

/**
 * Where the turret camera's hive readings are relative to gravity, so the tip judgement does not depend on where the
 * robot or turret looks from.
 * <p>
 * Camera frame: the SDK's ftc axes (x right, y out of the lens, z up). The camera sits on the turret facing the
 * turret's forward, its lens pitched CAM_PITCH_UP_DEG up, no roll; the robot is level. So world "up" seen from the
 * camera is (0, sin pitch, cos pitch) whatever the robot heading or turret angle: heights and the elevation of each
 * tag axis need nothing else. The judgement uses only those.
 * <p>
 * Field x, y (telemetry only, meaningful only with a real robot pose): the camera's field yaw is robot heading +
 * turret angle (Turret: robot-frame degrees, 0 = forward, + = left, 180 = back; ShotSolver aims with turret =
 * atan2(cell - turret axis) - heading, the same relation).
 */
@Configurable
public final class HiveGeometry {

    /** Lens axis above horizontal, degrees (CAD ASTROBEE-HONEYv2.5: 45). */
    public static double CAM_PITCH_UP_DEG = 45;
    /** Lens ahead of the turret axis, along the turret's forward, inches (older CAD measurement; telemetry x, y). */
    public static double CAM_FORWARD_IN = 5.5;
    /** Lens left of the turret axis, inches (older CAD measurement; telemetry x, y). */
    public static double CAM_LEFT_IN = 1.8;
    /** Lens above the floor, inches (older CAD measurement). */
    public static double CAM_HEIGHT_IN = 12.8;
    /**
     * Middle of a BIOBUZZ cluster's tag row in the cluster frame (AprilTag axes: x right, y down, z into the tags),
     * inches: SDK 12.0 AprilTagGameDatabase.getBioBuzzCluster puts the four tags at y 7.1874, z -5.622, x +-2.75/6.5.
     * The cluster origin itself is about 9 in from the tags, so range and height use this point.
     */
    public static final double[] TAG_ROW_CENTER = {0, 7.1874, -5.622};

    private HiveGeometry() {
    }

    /** Elevation above horizontal (degrees) of a camera-frame direction (ftc axes). Gravity only. */
    public static double elevationDeg(double x, double y, double z) {
        double length = Math.sqrt(x * x + y * y + z * z);
        if (!(length > 0)) {
            return Double.NaN;
        }
        double pitch = Math.toRadians(CAM_PITCH_UP_DEG);
        double up = (y * Math.sin(pitch) + z * Math.cos(pitch)) / length;
        return Math.toDegrees(Math.asin(Math.max(-1, Math.min(1, up))));
    }

    /** The tags' center above the floor, inches. Gravity only. */
    public static double worldHeightIn(TagReading r) {
        double pitch = Math.toRadians(CAM_PITCH_UP_DEG);
        return CAM_HEIGHT_IN + r.y * Math.sin(pitch) + r.z * Math.cos(pitch);
    }

    /** The camera's field yaw, degrees counterclockwise from +x: heading + turret angle (not wrapped). */
    public static double cameraYawDeg(double headingRad, double turretDeg) {
        return Math.toDegrees(headingRad) + turretDeg;
    }

    /** The lens position on the field: x, y, z inches. */
    public static double[] cameraPosition(double robotX, double robotY, double headingRad, double turretDeg) {
        double yaw = Math.toRadians(cameraYawDeg(headingRad, turretDeg));
        double axisX = robotX + ShotSolver.TURRET_OFFSET_FORWARD_IN * Math.cos(headingRad)
                - ShotSolver.TURRET_OFFSET_LEFT_IN * Math.sin(headingRad);
        double axisY = robotY + ShotSolver.TURRET_OFFSET_FORWARD_IN * Math.sin(headingRad)
                + ShotSolver.TURRET_OFFSET_LEFT_IN * Math.cos(headingRad);
        return new double[] {
                axisX + CAM_FORWARD_IN * Math.cos(yaw) - CAM_LEFT_IN * Math.sin(yaw),
                axisY + CAM_FORWARD_IN * Math.sin(yaw) + CAM_LEFT_IN * Math.cos(yaw),
                CAM_HEIGHT_IN};
    }

    /** A camera-frame vector (ftc axes) in field axes, for a camera at this field yaw (degrees). */
    public static double[] toWorld(double x, double y, double z, double cameraYawDeg) {
        double yaw = Math.toRadians(cameraYawDeg);
        double pitch = Math.toRadians(CAM_PITCH_UP_DEG);
        double cy = Math.cos(yaw);
        double sy = Math.sin(yaw);
        double cp = Math.cos(pitch);
        double sp = Math.sin(pitch);
        // camera axes in the world: right (sy, -cy, 0), lens (cp cy, cp sy, sp), up (-sp cy, -sp sy, cp)
        return new double[] {
                x * sy + y * cp * cy - z * sp * cy,
                -x * cy + y * cp * sy - z * sp * sy,
                y * sp + z * cp};
    }

    /**
     * The reading with its height and tag-axis elevations (gravity only, always filled in) and, when the heading,
     * turret angle and robot x, y are all finite, its field x, y (telemetry only).
     */
    public static TagReading locate(TagReading r, double robotX, double robotY, double headingRad, double turretDeg) {
        // right = up x normal (AprilTag: x = y cross z, with up = -y and normal = -z)
        double rightX = r.upY * r.normalZ - r.upZ * r.normalY;
        double rightY = r.upZ * r.normalX - r.upX * r.normalZ;
        double rightZ = r.upX * r.normalY - r.upY * r.normalX;
        double worldX = Double.NaN;
        double worldY = Double.NaN;
        if (Double.isFinite(headingRad) && Double.isFinite(turretDeg) && Double.isFinite(robotX)
                && Double.isFinite(robotY)) {
            double yaw = cameraYawDeg(headingRad, turretDeg);
            double[] camera = cameraPosition(robotX, robotY, headingRad, turretDeg);
            double[] offset = toWorld(r.x, r.y, r.z, yaw);
            worldX = camera[0] + offset[0];
            worldY = camera[1] + offset[1];
        }
        return r.withWorld(worldX, worldY, worldHeightIn(r), elevationDeg(r.upX, r.upY, r.upZ),
                elevationDeg(rightX, rightY, rightZ), elevationDeg(r.normalX, r.normalY, r.normalZ));
    }
}
