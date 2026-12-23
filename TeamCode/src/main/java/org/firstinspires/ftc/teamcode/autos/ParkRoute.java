package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.paths.BlueParkPaths;
import org.firstinspires.ftc.teamcode.paths.RedParkPaths;

/** Paths MainAutoPark uses. */
public interface ParkRoute {

    Path park();

    final class Red extends RedParkPaths implements ParkRoute {
    }

    final class Blue extends BlueParkPaths implements ParkRoute {
    }
}
