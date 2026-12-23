package org.firstinspires.ftc.teamcode.vision;

/**
 * One AprilTag (or tag cluster) seen in one camera frame. Camera-frame numbers use the SDK's ftc camera axes (x right,
 * y out of the lens, z up); world numbers (field inches, z up from the floor) are added by HiveGeometry.locate().
 */
public final class TagReading {
    public final int id;
    /** ftcPose angles in the camera frame, degrees (telemetry only: they change with the viewpoint). */
    public final double roll;
    public final double pitch;
    public final double yaw;
    /** The tags' center relative to the camera, inches, ftc camera axes (for a cluster: the middle of its tag row). */
    public final double x;
    public final double y;
    public final double z;
    /** The tags' up direction (unit vector, ftc camera axes): up along the tag face, as the tags are printed. */
    public final double upX;
    public final double upY;
    public final double upZ;
    /** The tag face's normal (unit vector, ftc camera axes), pointing out of the face toward the viewer. */
    public final double normalX;
    public final double normalY;
    public final double normalZ;
    /** The detector's confidence: AprilTagSingleDetection.decisionMargin, or a cluster's percentClusterFound. */
    public final double decisionMargin;
    /** The tags' center on the field, inches (NaN without the robot pose and turret angle). */
    public final double worldX;
    public final double worldY;
    /** The tags' center above the floor, inches (NaN when unknown). Needs only the camera mount, not the pose. */
    public final double worldHeightIn;
    /**
     * Elevation above horizontal (degrees, gravity only: needs the camera pitch, never the heading or turret) of the
     * tag's up axis, its right axis (along the tag row) and its face normal. NaN when unknown.
     */
    public final double elevUpDeg;
    public final double elevRightDeg;
    public final double elevNormalDeg;

    private TagReading(int id, double roll, double pitch, double yaw, double x, double y, double z, double upX,
            double upY, double upZ, double normalX, double normalY, double normalZ, double decisionMargin,
            double worldX, double worldY, double worldHeightIn, double elevUpDeg, double elevRightDeg,
            double elevNormalDeg) {
        this.id = id;
        this.roll = roll;
        this.pitch = pitch;
        this.yaw = yaw;
        this.x = x;
        this.y = y;
        this.z = z;
        this.upX = upX;
        this.upY = upY;
        this.upZ = upZ;
        this.normalX = normalX;
        this.normalY = normalY;
        this.normalZ = normalZ;
        this.decisionMargin = decisionMargin;
        this.worldX = worldX;
        this.worldY = worldY;
        this.worldHeightIn = worldHeightIn;
        this.elevUpDeg = elevUpDeg;
        this.elevRightDeg = elevRightDeg;
        this.elevNormalDeg = elevNormalDeg;
    }

    /**
     * From the SDK's rawPose: translation (tx, ty, tz) and row-major 3x3 rotation r, both in OpenCV camera axes (x
     * right, y down, z out of the lens), mapping tag/cluster-frame points into the camera: p_cam = r * p_obj + t. The
     * tag/cluster frame is AprilTag's: x right, y DOWN the tag face, z INTO the face. centerInObject is the tags'
     * center in that frame (HiveGeometry.TAG_ROW_CENTER for a BIOBUZZ cluster), or null for the frame origin.
     */
    public static TagReading fromRawPose(int id, double tx, double ty, double tz, double[] r, double[] centerInObject,
            double roll, double pitch, double yaw, double decisionMargin) {
        double ox = centerInObject == null ? 0 : centerInObject[0];
        double oy = centerInObject == null ? 0 : centerInObject[1];
        double oz = centerInObject == null ? 0 : centerInObject[2];
        double cx = tx + r[0] * ox + r[1] * oy + r[2] * oz;
        double cy = ty + r[3] * ox + r[4] * oy + r[5] * oz;
        double cz = tz + r[6] * ox + r[7] * oy + r[8] * oz;
        // OpenCV (x, y, z) -> ftc (x, z, -y). Up = -(object y) = -column 1; outward normal = -(object z) = -column 2.
        return new TagReading(id, roll, pitch, yaw, cx, cz, -cy,
                -r[1], -r[7], r[4],
                -r[2], -r[8], r[5],
                decisionMargin, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN);
    }

    /** A reading with only its world height and every tag axis at elevDeg (tests and the sim). */
    public static TagReading world(int id, double worldHeightIn, double elevDeg, double decisionMargin) {
        return world(id, worldHeightIn, elevDeg, elevDeg, elevDeg, decisionMargin);
    }

    /** A reading with only its world height and tag-axis elevations (degrees) known (tests and the sim). */
    public static TagReading world(int id, double worldHeightIn, double elevUpDeg, double elevRightDeg,
            double elevNormalDeg, double decisionMargin) {
        double n = Double.NaN;
        return new TagReading(id, 0, 0, 0, n, n, n, n, n, n, n, n, n, decisionMargin, n, n, worldHeightIn,
                elevUpDeg, elevRightDeg, elevNormalDeg);
    }

    /** This reading with its world numbers filled in. */
    public TagReading withWorld(double worldX, double worldY, double worldHeightIn, double elevUpDeg,
            double elevRightDeg, double elevNormalDeg) {
        return new TagReading(id, roll, pitch, yaw, x, y, z, upX, upY, upZ, normalX, normalY, normalZ, decisionMargin,
                worldX, worldY, worldHeightIn, elevUpDeg, elevRightDeg, elevNormalDeg);
    }

    /** Straight-line distance from the lens to the tags' center, inches. */
    public double rangeIn() {
        return Math.sqrt(x * x + y * y + z * z);
    }
}
