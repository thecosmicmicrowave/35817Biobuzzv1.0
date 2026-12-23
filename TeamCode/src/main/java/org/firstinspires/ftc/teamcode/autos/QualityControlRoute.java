package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.paths.BlueQualityControlPaths;
import org.firstinspires.ftc.teamcode.paths.RedQualityControlPaths;

/** Paths MainAutoQualityControl uses. */
public interface QualityControlRoute {

    Path toshoot();

    Path flowerintake();

    Path flower1backout();

    Path park();

    final class Red extends RedQualityControlPaths implements QualityControlRoute {
    }

    final class Blue extends BlueQualityControlPaths implements QualityControlRoute {
    }
}
