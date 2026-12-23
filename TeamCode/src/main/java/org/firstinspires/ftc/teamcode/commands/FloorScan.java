package org.firstinspires.ftc.teamcode.commands;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.vision.BallFinder;
import org.firstinspires.ftc.teamcode.vision.BallPicker;
import org.firstinspires.ftc.teamcode.vision.FloorBall;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * The look-around before a floor pickup: the balls seen so far (field inches, each look taken from the robot's pose
 * at that look) and which scan turn comes next. Turns in place at the start position: first FloorCommands.SCAN_LEFT_DEG
 * left of the start heading, then FloorCommands.SCAN_RIGHT_DEG right, skipping a side whose in-place turn would sweep the footprint into
 * a wall or the hive frame (BallPicker.turnClear), and stopping as soon as maxBalls balls on our half have been seen.
 * <p>
 * The camera views of neighbouring looks overlap, so a ball from a later look within FloorCommands.SCAN_MERGE_IN of
 * one from an earlier look is the same ball; the position from the look where it sat nearer the image centre (less
 * lens distortion, less range error at the edges) is kept. Balls within one look are never merged (the finder has
 * already fused its frames). A look that fails (throws or returns null) adds nothing and loses nothing.
 */
final class FloorScan {

    private static final int LEFT = 0;
    private static final int RIGHT = 1;
    private static final int DONE = 2;

    private final Pose home;
    private final List<FloorBall> balls = new ArrayList<>();
    /** |bearing| off the camera's heading when each ball was seen, radians. */
    private final List<Double> offCentre = new ArrayList<>();
    /** The look each ball was last placed by. */
    private final List<Integer> lookOf = new ArrayList<>();
    private int looks;
    private BallFinder.Look pending;
    private Pose pendingPose;
    private int pendingLook;
    private int side = LEFT;
    private double heading;
    private boolean turned;
    private int sides;

    FloorScan(Pose start) {
        home = start;
        heading = start.heading();
    }

    /** One look from this pose; balls merged into what earlier looks saw. Never throws. */
    void look(Pose pose, BallFinder finder) {
        int look = looks++;
        List<FloorBall> seen;
        try {
            seen = finder.look(pose);
        } catch (RuntimeException e) {
            return;
        }
        add(seen, pose, look);
    }

    /**
     * Start the same look spread over loops: poll it with pollLook() once per loop until that returns true. A start
     * that fails is a finished look that adds nothing.
     */
    void startLook(Pose pose, BallFinder finder) {
        pendingLook = looks++;
        pendingPose = pose;
        try {
            pending = finder.startLook(pose);
        } catch (RuntimeException e) {
            pending = null;
        }
    }

    /** One poll of the look started by startLook(); never blocks. True once it is done (its balls merged in). */
    boolean pollLook() {
        if (pending == null) {
            return true;
        }
        List<FloorBall> seen;
        try {
            seen = pending.poll();
        } catch (RuntimeException e) {
            pending = null;
            return true;
        }
        if (seen == null) {
            return false;
        }
        pending = null;
        add(seen, pendingPose, pendingLook);
        return true;
    }

    /** Merge one look's balls (seen from pose) into the balls so far. */
    private void add(List<FloorBall> seen, Pose pose, int look) {
        if (seen == null) {
            return;
        }
        for (FloorBall b : seen) {
            double bearing = Math.atan2(b.y - pose.y(), b.x - pose.x()) - pose.heading();
            double off = Math.abs(Math.atan2(Math.sin(bearing), Math.cos(bearing)));
            int same = -1;
            double nearest = FloorCommands.SCAN_MERGE_IN;
            for (int i = 0; i < balls.size(); i++) {
                double d = Math.hypot(balls.get(i).x - b.x, balls.get(i).y - b.y);
                if (lookOf.get(i) != look && d < nearest) {
                    nearest = d;
                    same = i;
                }
            }
            if (same < 0) {
                balls.add(b);
                offCentre.add(off);
                lookOf.add(look);
            } else if (off < offCentre.get(same)) {
                balls.set(same, b);
                offCentre.set(same, off);
                lookOf.set(same, look);
            }
        }
    }

    /** Every ball seen so far, merged across looks. */
    List<FloorBall> balls() {
        return Collections.unmodifiableList(new ArrayList<>(balls));
    }

    int looks() {
        return looks;
    }

    /** The robot has turned away from the start heading (it must turn back before planning). */
    boolean turned() {
        return turned;
    }

    /** The start position and heading. */
    Pose home() {
        return home;
    }

    /**
     * The heading (radians) to turn to for the next look, or NaN when the scan is over: enough balls on our half, both
     * sides done, or the remaining sides unsafe to turn to from the current heading.
     */
    double next(Alliance alliance, int maxBalls) {
        return next(alliance, maxBalls, balls);
    }

    /** next() with "enough" counted over these balls (the pickup's continuous watch) instead of this scan's looks. */
    double next(Alliance alliance, int maxBalls, List<FloorBall> seen) {
        return next(alliance, maxBalls, seen, Collections.<FloorBall>emptyList());
    }

    /** next(), also skipping a side whose turn would bring the footprint too close to a nectar (BallPicker). */
    double next(Alliance alliance, int maxBalls, List<FloorBall> seen, List<FloorBall> nectar) {
        while (side != DONE) {
            if (enough(alliance, maxBalls, seen)) {
                side = DONE;
                break;
            }
            double turn = side == LEFT ? FloorCommands.SCAN_LEFT_DEG : -FloorCommands.SCAN_RIGHT_DEG;
            side++;
            double target = home.heading() + Math.toRadians(turn);
            if (BallPicker.turnClear(home.x(), home.y(), heading, target, nectar)) {
                heading = target;
                turned = true;
                sides++;
                return target;
            }
        }
        return Double.NaN;
    }

    /** Sides turned to so far. */
    int sides() {
        return sides;
    }

    /** At least maxBalls of these balls are on our half. */
    boolean enough(Alliance alliance, int maxBalls, List<FloorBall> seen) {
        int n = 0;
        for (FloorBall b : seen) {
            if (BallPicker.ballOnOurHalf(alliance, b.x)) {
                n++;
            }
        }
        return n >= maxBalls;
    }
}
