package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.paths.BlueAutoPaths;
import org.firstinspires.ftc.teamcode.paths.RedAutoPaths;

/** Paths MainAuto2Tip uses. */
public interface AutoRoute {

    Path intakegarden();

    Path gardencheckpass();

    Path hivebshoot();

    Path flowerintake();

    Path hivebcheck();

    Path flower2prep();

    Path flowertake();

    /** Made B (the check read A up). */
    Path hiveashoot();

    Path parkmade();

    /** Missed B. */
    Path hivebreshoot();

    Path parkmissed();

    final class Red extends RedAutoPaths implements AutoRoute {
    }

    final class Blue extends BlueAutoPaths implements AutoRoute {
    }
}
