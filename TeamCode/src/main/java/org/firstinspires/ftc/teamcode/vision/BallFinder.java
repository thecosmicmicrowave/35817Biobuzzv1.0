package org.firstinspires.ftc.teamcode.vision;

import com.pedropathing.math.Pose;

import java.util.ArrayList;
import java.util.List;

/** Sees pollen on the floor: the Limelight on the robot, a fake in the sim and tests. */
public interface BallFinder {

    /** A look in progress: poll it once per loop. */
    interface Look {
        /** Never blocks: null while the look is still reading frames, then the balls (the same list every call). */
        List<FloorBall> poll();
    }

    /** One look at the floor (a few frames averaged) from this robot pose: ball centres on the field. Blocks. */
    List<FloorBall> look(Pose robotPose);

    /**
     * The same look, spread over loops: the pose is the robot's when the look starts (it should be settled). A finder
     * without its own incremental look does the whole look when it starts and is done on the first poll.
     */
    default Look startLook(Pose robotPose) {
        final List<FloorBall> balls = look(robotPose);
        return () -> balls;
    }

    /**
     * Looking while the robot moves: every frame is placed with the robot pose at its capture time (from a
     * PoseHistory the caller records every loop) and fused in field inches (BallTracker). Poll it once per loop.
     */
    interface Watch {
        /** One camera read at most; never blocks or sleeps. */
        void poll();

        /** The balls seen so far (field inches). */
        List<FloorBall> balls();

        /** Frames accepted so far (not blurred, not from before the watch). */
        int frames();

        /** Telemetry: a summary, the skip counts, then one line per ball. Built when asked, not every poll. */
        List<String> lines();

        /** True when this watch can never see anything (no camera): do not wait for its frames. */
        default boolean blind() {
            return false;
        }
    }

    /**
     * A watch placing frames with this history. A finder without its own takes one whole look() per poll from the
     * newest recorded pose, as one frame captured then (fine for a still robot only).
     */
    default Watch watch(final PoseHistory history) {
        final BallTracker tracker = new BallTracker(history, history.newestNs());
        return new Watch() {
            @Override
            public void poll() {
                Pose pose = history.poseAt(history.newestNs());
                if (pose == null) {
                    return;
                }
                try {
                    tracker.addPlaced(history.newestNs(), look(pose));
                } catch (RuntimeException e) {
                    // A failed look adds nothing.
                }
            }

            @Override
            public List<FloorBall> balls() {
                return tracker.balls();
            }

            @Override
            public int frames() {
                return tracker.frames();
            }

            @Override
            public List<String> lines() {
                List<String> lines = new ArrayList<>();
                lines.add(tracker.frames() + " looks -> " + tracker.balls().size() + " balls");
                return lines;
            }
        };
    }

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
            public Watch watch(PoseHistory history) {
                return new Watch() {
                    @Override
                    public void poll() {
                    }

                    @Override
                    public List<FloorBall> balls() {
                        return new ArrayList<>();
                    }

                    @Override
                    public int frames() {
                        return 0;
                    }

                    @Override
                    public List<String> lines() {
                        List<String> lines = new ArrayList<>();
                        lines.add(reason);
                        return lines;
                    }

                    @Override
                    public boolean blind() {
                        return true;
                    }
                };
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
