package org.firstinspires.ftc.teamcode.paths;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.field.Field;

public class RedAutoPaths {

    private final PoseFactory poseFactory = PoseFactory.degrees().mirrorX(Field.SIZE_IN / 2).mirrorY(Field.SIZE_IN / 2);

    // Blue's literals, word for word: the PoseFactory turns them 180 deg about the field centre.
    private final Pose start = poseFactory.of(110.4655, 133.1235, 0);
    // x 133 (old 2 Tip), not the drawn 133.4662: the front bumper stays within 1.5 in of the wall.
    private final Pose intakegarden = poseFactory.of(133.0, 132.9707, 0);
    private final Pose gardencheckpass = poseFactory.of(107.1633, 112.3193, 0);
    private final Pose hivebshoot = poseFactory.of(94.70, 19.42, 0);
    private final Pose hivebshootControl1 = poseFactory.of(128.5548, 44.5988, 0);
    // Flower 1 end from the old 2 Tip route (adjusted on the field), not the drawn (94.70, 13.5716).
    private final Pose flowerintake = poseFactory.of(94.9125, 13.5716, 270);
    private final Pose hivebcheck = poseFactory.of(121.9821, 44.4043, 0);
    private final Pose hivebcheckControl1 = poseFactory.of(91.2293, 24.9345, 0);
    // Flower 2 points from the old 2 Tip route (adjusted on the field), not the drawn (122.1271, 94.2006) and
    // (127.1933, 94.20).
    private final Pose flower2prep = poseFactory.of(123.4717, 94.3375, 0);
    private final Pose flowertake = poseFactory.of(127.1933, 93.8924, 0);
    private final Pose hiveashoot = poseFactory.of(107.6729, 119.4958, 0);
    private final Pose parkmade = poseFactory.of(130.9716, 45.7937, 0);
    private final Pose parkmadeControl1 = poseFactory.of(109.1068, 90.7098, 0);
    private final Pose parkmadeControl2 = poseFactory.of(135.2815, 80.2495, 0);
    private final Pose hivebreshoot = poseFactory.of(94.6085, 21.9730, 0);
    private final Pose hivebreshootControl1 = poseFactory.of(111.4773, 95.6320, 0);
    private final Pose hivebreshootControl2 = poseFactory.of(110.3348, 25.5940, 0);
    private final Pose parkmissed = poseFactory.of(124.4839, 22.7614, 0);

    /** Stage 1. Preload volley first; then intake through this path, then 250 ms more. */
    public Path intakegarden() {
        return Paths.line(start, intakegarden).constant(intakegarden);
    }

    /** Stage 1. Just drive, no stop: the routine chains it with hivebshoot. */
    public Path gardencheckpass() {
        return Paths.line(intakegarden, gardencheckpass).constant(gardencheckpass);
    }

    /** Stage 1. Drive, then shoot the garden balls at B and deploy the flower arm. */
    public Path hivebshoot() {
        return Paths.curve(gardencheckpass, hivebshootControl1, hivebshoot).tangent();
    }

    /** Stage 2. Drive into flower 1 at 75% while shooting the whole time (balls go straight to the shooter). */
    public Path flowerintake() {
        return Paths.line(hivebshoot, flowerintake).constant(flowerintake);
    }

    /** Stage 2. Drive, then check the hive (turret on cell B). */
    public Path hivebcheck() {
        return Paths.curve(flowerintake, hivebcheckControl1, hivebcheck).reverseTangent();
    }

    /** Stage 2. Flower arm stays deployed; just drive. */
    public Path flower2prep() {
        return Paths.line(hivebcheck, flower2prep).heading(Interpolator.piecewise()
                .until(0.738832, Interpolator.tangent.reverse())
                .until(1, Interpolator.constant(flower2prep)));
    }

    /** Stage 2. Intake through this path, then 250 ms more, then stow the flower arm. */
    public Path flowertake() {
        return Paths.line(flower2prep, flowertake).constant(flowertake);
    }

    /** Made B (the hive tipped back: A up). Drive, then shoot at A. */
    public Path hiveashoot() {
        return Paths.line(flowertake, hiveashoot).constant(hiveashoot);
    }

    /** Made B. Park. */
    public Path parkmade() {
        return Paths.curve(hiveashoot, parkmadeControl1, parkmadeControl2, parkmade).reverseTangent();
    }

    /** Missed B. Drive, then shoot at B again. */
    public Path hivebreshoot() {
        return Paths.curve(flowertake, hivebreshootControl1, hivebreshootControl2, hivebreshoot).reverseTangent();
    }

    /** Missed B. Park. */
    public Path parkmissed() {
        return Paths.line(hivebreshoot, parkmissed).constant(parkmissed);
    }
}
