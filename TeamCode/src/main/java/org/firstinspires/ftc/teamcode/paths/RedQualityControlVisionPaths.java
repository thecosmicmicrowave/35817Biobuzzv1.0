package org.firstinspires.ftc.teamcode.paths;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.field.Field;

/**
 * Quality Control Vision auto, starting on the audience side. Red: the blue points turned 180 degrees about the field center.
 * Quality Control's start, flower 1 and backout, then out to the vision spot (point2), park at point3, and the shot
 * back at the start pose with its park (visualizer exports, 2026-12-03).
 */
public class RedQualityControlVisionPaths {

    private final PoseFactory poseFactory = PoseFactory.degrees().mirrorX(Field.SIZE_IN / 2).mirrorY(Field.SIZE_IN / 2);

    // Same start as Quality Control: front bumper on the audience wall, facing 270 (the export's 90 was for the back
    // on the wall). Also the shot pose: from here cell B is almost straight behind the robot, where the turret centers
    // (Turret.CENTER_DEG faces the back), and facing 270 nothing turns near the wall.
    private final Pose start = poseFactory.of(79.4871, 11.0225, 270);
    private final Pose flowerintake = poseFactory.of(94.9125, 13.57, 270);
    private final Pose flowerintakeControl1 = poseFactory.of(87.9806, 44.6807, 0);
    private final Pose flower1backout = poseFactory.of(94.7019, 19.42, 270);
    private final Pose point2 = poseFactory.of(114.4942, 21.764, -180);
    private final Pose point2Segment1Heading = poseFactory.of(114.4942, 21.764, 270);
    private final Pose point2Segment2Start = poseFactory.of(114.4942, 21.764, -90);
    private final Pose point2Segment2End = poseFactory.of(114.4942, 21.764, 180);
    private final Pose point3 = poseFactory.of(127.1503, 21.9331, 180);
    private final Pose parkfromstart = poseFactory.of(126.8703, 21.8482, 270);
    /** Second floor scan spot, beside flower 1 toward the centre line: first facing the wall, then under the hive. */
    /** point2 turned 135 deg left (from 180): looking into the back corner and round the robot. */
    private final Pose cornerLook = poseFactory.of(114.4942, 21.764, 315);
    private final Pose scan2 = poseFactory.of(84.06531281588808, 25, 270);
    private final Pose scan2UnderHive = poseFactory.of(84.06531281588808, 25, 90);

    /** Curve into flower 1 facing 270 the whole way (Quality Control's). */
    public Path flowerintake() {
        return Paths.curve(start, flowerintakeControl1, flowerintake).constant(flowerintake);
    }

    /** Back straight out of flower 1 (shoot here). */
    public Path flower1backout() {
        return Paths.line(flowerintake, flower1backout).constant(flower1backout);
    }

    /** Out to point2, where the hive is watched: 270 for the first half, then turning to 180. */
    public Path tovision() {
        return Paths.line(flower1backout, point2).heading(Interpolator.piecewise()
                .until(0.5, Interpolator.constant(point2Segment1Heading))
                .until(1, Interpolator.linear(point2Segment2Start, point2Segment2End)));
    }

    /** point2 to point3: park when the hive did not tip. */
    public Path park() {
        return Paths.line(point2, point3).constant(point3);
    }

    /** From the start (shot) pose to the park, over flower 1, facing 270. */
    public Path parkfromstart() {
        return Paths.curve(start, flowerintakeControl1, parkfromstart).constant(parkfromstart);
    }

    /** point2 facing the back corner (315). */
    public Pose cornerLookPose() {
        return cornerLook;
    }

    /** Second floor scan, facing the wall (270). */
    public Pose scan2Pose() {
        return scan2;
    }

    /** Second floor scan spot, turned round to look under the hive (90). */
    public Pose scan2UnderHivePose() {
        return scan2UnderHive;
    }

    /** Where park() ends; a park from wherever the floor pickup ended drives here. */
    public Pose parkPose() {
        return point3;
    }
}
