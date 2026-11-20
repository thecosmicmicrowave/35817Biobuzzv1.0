package org.firstinspires.ftc.teamcode.vision;

import com.pedropathing.math.Pose;

import java.util.ArrayList;
import java.util.List;

/** Test and sim stand-in for the Limelight: returns the balls the test placed. */
public class FakeBallFinder implements BallFinder {
    public final List<FloorBall> balls = new ArrayList<>();
    public int looks = 0;
    public int closes = 0;
    public Pose lastPose = null;
    public boolean returnNull = false;
    public boolean throwOnLook = false;
    public boolean throwOnClose = false;
    /** Off: every ball is returned. On: only the balls the real camera could see (see inView). */
    public boolean cameraView = false;

    /** Half the horizontal field of view kept (degrees), a little inside the Limelight 3A's +-29.8. */
    public static final double VIEW_HALF_DEG = 27;
    /** Nearest ground range from the lens at which a ball centre is still in the picture. */
    public static final double MIN_RANGE_IN = 10.5;

    /** True if the ball is within the view cone from the lens (CAM_FORWARD_IN ahead of the centre) and range. */
    public static boolean inView(Pose robot, FloorBall ball) {
        double lensX = robot.x() + BallGeometry.CAM_FORWARD_IN * Math.cos(robot.heading());
        double lensY = robot.y() + BallGeometry.CAM_FORWARD_IN * Math.sin(robot.heading());
        double dx = ball.x - lensX;
        double dy = ball.y - lensY;
        double range = Math.hypot(dx, dy);
        double bearing = Math.atan2(dy, dx) - robot.heading();
        bearing = Math.atan2(Math.sin(bearing), Math.cos(bearing));
        return range >= MIN_RANGE_IN && range <= BallGeometry.MAX_RANGE_IN
                && Math.abs(bearing) <= Math.toRadians(VIEW_HALF_DEG);
    }

    @Override
    public List<FloorBall> look(Pose robotPose) {
        looks++;
        lastPose = robotPose;
        if (throwOnLook) {
            throw new IllegalStateException("limelight gone");
        }
        if (returnNull) {
            return null;
        }
        List<FloorBall> out = new ArrayList<>();
        for (FloorBall ball : balls) {
            if (!cameraView || inView(robotPose, ball)) {
                out.add(ball);
            }
        }
        return out;
    }

    @Override
    public void close() {
        closes++;
        if (throwOnClose) {
            throw new IllegalStateException("close failed");
        }
    }

    @Override
    public String problem() {
        return "";
    }
}
