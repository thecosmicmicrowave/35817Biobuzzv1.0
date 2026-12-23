package org.firstinspires.ftc.teamcode.paths;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/** Park auto, starting in the audience-side corner. Blue points, field inches (visualizer export). */
public class BlueParkPaths {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(118.7605, 8.385, 90);
    private final Pose park = poseFactory.of(136.2687, 22.7163, 90);

    /** Out of the corner. */
    public Path park() {
        return Paths.line(start, park).constant(park);
    }
}
