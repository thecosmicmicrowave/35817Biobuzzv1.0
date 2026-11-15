package org.firstinspires.ftc.teamcode.vision;

import com.pedropathing.math.Pose;

import java.util.ArrayList;
import java.util.List;

/** Sees pollen on the floor: the Limelight on the robot, a fake in the sim and tests. */
public interface BallFinder {

    /** One look at the floor (a few frames averaged) from this robot pose: ball centres on the field. */
    List<FloorBall> look(Pose robotPose);

    /** Release the camera. Safe to call twice. */
    void close();

    /** Why no balls can be seen ("" when the camera is running). */
    String problem();

    /** A finder with no camera: never sees a ball, with the reason shown on telemetry. */
    static BallFinder missing(String reason) {
        return new BallFinder() {
            @Override
            public List<FloorBall> look(Pose robotPose) {
                return new ArrayList<>();
            }

            @Override
            public void close() {
            }

            @Override
            public String problem() {
                return reason;
            }
        };
    }
}
