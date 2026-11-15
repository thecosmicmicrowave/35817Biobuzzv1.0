package org.firstinspires.ftc.teamcode.vision;

/** One AprilTag seen in one camera frame. */
public final class TagReading {
    public final int id;
    /** The tag's roll in the camera frame, degrees (ftcPose.roll). */
    public final double tiltDeg;
    /** The tag's height relative to the camera, inches, up positive (ftcPose.z). */
    public final double heightIn;
    /** The detector's confidence (AprilTagSingleDetection.decisionMargin). */
    public final double decisionMargin;

    public TagReading(int id, double tiltDeg, double heightIn, double decisionMargin) {
        this.id = id;
        this.tiltDeg = tiltDeg;
        this.heightIn = heightIn;
        this.decisionMargin = decisionMargin;
    }
}
