package org.firstinspires.ftc.teamcode.paths;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.field.Field;

/** Park auto, starting in the audience-side corner. Red: the blue points turned 180 degrees about the field center. */
public class RedParkPaths {

    private final PoseFactory poseFactory = PoseFactory.degrees().mirrorX(Field.SIZE_IN / 2).mirrorY(Field.SIZE_IN / 2);

    private final Pose start = poseFactory.of(118.7605, 8.385, 90);
    private final Pose park = poseFactory.of(136.08, 22.7163, 90);

    /** Out of the corner. */
    public Path park() {
        return Paths.line(start, park).constant(park);
    }
}
