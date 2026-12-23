package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.paths.BlueQualityControlVisionPaths;
import org.firstinspires.ftc.teamcode.paths.RedQualityControlVisionPaths;

/** Paths MainAutoQualityControlVision uses. */
public interface QualityControlVisionRoute {

    Path flowerintake();

    Path flower1backout();

    Path tovision();

    Path park();

    Path parkfromstart();

    Pose parkPose();

    Pose cornerLookPose();

    Pose scan2Pose();

    Pose scan2UnderHivePose();

    final class Red extends RedQualityControlVisionPaths implements QualityControlVisionRoute {
    }

    final class Blue extends BlueQualityControlVisionPaths implements QualityControlVisionRoute {
    }
}
