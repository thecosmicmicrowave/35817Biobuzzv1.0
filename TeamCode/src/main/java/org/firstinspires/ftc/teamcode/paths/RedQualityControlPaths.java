package org.firstinspires.ftc.teamcode.paths;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.field.Field;

/** Quality Control auto, starting on the audience side. Red: the blue points turned 180 degrees about the field center. */
public class RedQualityControlPaths {

    private final PoseFactory poseFactory = PoseFactory.degrees().mirrorX(Field.SIZE_IN / 2).mirrorY(Field.SIZE_IN / 2);

    // Facing the audience wall (270), front bumper flush with it: the pose point is 9.70 behind the bumper (CAD).
    private final Pose start = poseFactory.of(78.81, 10, 270); // right side on the field middle seam (70.75 + ROBOT_SIDE_IN 8.06), was x 79.4871
    // 2026-12-05 route: shoot in front of flower 1, then straight in and out of it.
    private final Pose shootspot = poseFactory.of(94.91, 19.83, 270);
    private final Pose shootspotControl1 = poseFactory.of(80.289, 28.1533, 0);
    private final Pose flowerintake = poseFactory.of(95.0539, 12.5, 270);
    private final Pose flower1backout = poseFactory.of(94.6369, 20.0454, 270);
    private final Pose park = poseFactory.of(125.8044, 20.1312, 270);

    /** Curve off the wall to the spot in front of flower 1, facing 270 (the arm deploys on the way); wait, shoot. */
    public Path toshoot() {
        return Paths.curve(start, shootspotControl1, shootspot).constant(shootspot);
    }

    /** Straight into flower 1 facing 270, intaking. */
    public Path flowerintake() {
        return Paths.line(shootspot, flowerintake).constant(flowerintake);
    }

    /** Back straight out of flower 1 (shoot here). */
    public Path flower1backout() {
        return Paths.line(flowerintake, flower1backout).constant(flower1backout);
    }

    /** Slide over toward the right wall and park. */
    public Path park() {
        return Paths.line(flower1backout, park).constant(park);
    }
}
