package org.firstinspires.ftc.teamcode.vision;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;

/**
 * Balls on the field from camera frames taken while the robot moves. Each frame is placed with the robot pose at
 * its CAPTURE time (PoseHistory), so frames from a turn or a drive land where the balls really are; then frames are
 * fused in FIELD inches into tracks (one ball each).
 * <ul>
 * <li>A frame captured before the watch began (minus LimelightBallFinder.FRESH_SLACK_MS) or before the oldest pose
 *     on record is TOO_OLD: no pose to place it with.</li>
 * <li>A frame captured while turning faster than MAX_LOOK_TURN_DEG_S or driving faster than MAX_LOOK_SPEED_IN_S
 *     (from the pose history around the capture time) is BLURRED and dropped.</li>
 * <li>Matching: each frame, every track takes at most one detection (nearest pairs first; leftovers start new
 *     tracks). The offset between a detection and a track's mean is split along the line of sight from the lens
 *     (at capture) and across it. Across: within MATCH_IN. Along: within the larger of MATCH_IN and the range a
 *     LimelightBallFinder.MATCH_DEG change in ty makes there, because a small ty jitter is inches of range at a
 *     distance (that is why the old look fused in camera angles). Two detections of one frame never join one track,
 *     so two balls seen together always stay two; and if a frame shows two detections a ball apart that both match
 *     one track (the track was built from one box round two balls), that track restarts at its own detection
 *     instead of averaging in the merged position.</li>
 * <li>A track is a ball once seen in MIN_SEEN_FRAMES frames; nothing is a ball before LimelightBallFinder.MIN_FRAMES
 *     frames have been accepted (one or two frames cannot tell a ball from a flicker).</li>
 * </ul>
 * With the robot still this gives the same balls as the old look (same frames, the same tracks, means within
 * rounding).
 */
@Configurable
public final class BallTracker {

    /**
     * Across the line of sight, a detection within this of a track's mean is the same ball, inches. Below the 2.8 in
     * between two touching balls, so two touching balls seen in different frames stay two.
     */
    public static double MATCH_IN = 2.5;
    /** A track must be seen in at least this many accepted frames to be a ball (one-frame false positives). */
    public static int MIN_SEEN_FRAMES = 2;
    /** Frames captured while turning faster than this (deg/s) are blurred and dropped. */
    public static double MAX_LOOK_TURN_DEG_S = 90;
    /** Frames captured while driving faster than this (in/s) are blurred and dropped. */
    public static double MAX_LOOK_SPEED_IN_S = 40;

    public static final int ACCEPTED = 0;
    public static final int BLURRED = 1;
    public static final int TOO_OLD = 2;

    private final PoseHistory history;
    private final long startNs;
    /** The radius of the balls this tracker places (pollen or nectar), inches. */
    private final double radiusIn;
    /** {sumX, sumY, hits, sumConfidence, sumRw, rwCount, sumRh, rhCount}. */
    private final List<double[]> tracks = new ArrayList<>();
    private int frames;
    private int blurred;
    private int tooOld;
    private int boxes;
    private int splits;

    /** Two detections of one frame at least this share of a ball diameter apart are two balls (not a double box). */
    private static final double SPLIT_SHARE = 0.75;

    /** Tracks restarted because one frame showed them to be two balls merged. */
    public int splits() {
        return splits;
    }

    /** startNs: when the watch began (frames captured before it are too old). Pollen (BallGeometry.BALL_RADIUS_IN). */
    public BallTracker(PoseHistory history, long startNs) {
        this(history, startNs, BallGeometry.BALL_RADIUS_IN);
    }

    /**
     * A tracker for balls of this radius, inches (BallGeometry.NECTAR_RADIUS_IN for nectar): frames are placed with
     * the ball centre that high, and the split test uses its diameter. Read once, here.
     */
    public BallTracker(PoseHistory history, long startNs, double radiusIn) {
        this.history = history;
        this.startNs = startNs;
        this.radiusIn = radiusIn;
    }

    /** One frame's detector boxes {tx, ty[, confidence[, box rw, box rh]]} (degrees), captured at captureNs. */
    public int addFrame(long captureNs, List<double[]> frameBoxes) {
        int gate = gate(captureNs);
        if (gate != ACCEPTED) {
            return gate;
        }
        Pose pose = history.poseAt(captureNs);
        List<double[]> dets = new ArrayList<>();
        for (double[] box : frameBoxes) {
            FloorBall ball = BallGeometry.toField(box[0], box[1], pose, radiusIn);
            if (ball != null) {
                dets.add(new double[] {ball.x, ball.y, box.length > 2 ? box[2] : 0,
                        box.length > 3 ? box[3] : Double.NaN, box.length > 4 ? box[4] : Double.NaN});
            }
        }
        fuse(pose, dets);
        return ACCEPTED;
    }

    /** One frame of balls already on the field (a finder that places its own), captured at captureNs. */
    public int addPlaced(long captureNs, List<FloorBall> balls) {
        int gate = gate(captureNs);
        if (gate != ACCEPTED) {
            return gate;
        }
        List<double[]> dets = new ArrayList<>();
        if (balls != null) {
            for (FloorBall b : balls) {
                dets.add(new double[] {b.x, b.y, 0, Double.NaN, Double.NaN});
            }
        }
        fuse(history.poseAt(captureNs), dets);
        return ACCEPTED;
    }

    private int gate(long captureNs) {
        long slack = (long) (LimelightBallFinder.FRESH_SLACK_MS * 1e6);
        if (history.isEmpty() || captureNs < Math.max(startNs, history.oldestNs()) - slack) {
            tooOld++;
            return TOO_OLD;
        }
        if (history.turnRateDegS(captureNs) > MAX_LOOK_TURN_DEG_S
                || history.speedInS(captureNs) > MAX_LOOK_SPEED_IN_S) {
            blurred++;
            return BLURRED;
        }
        frames++;
        return ACCEPTED;
    }

    /** Merge one accepted frame's field detections {x, y, confidence}, seen from pose. */
    private void fuse(Pose pose, List<double[]> dets) {
        boxes += dets.size();
        double lensX = pose.x() + BallGeometry.CAM_FORWARD_IN * Math.cos(pose.heading())
                - BallGeometry.CAM_LEFT_IN * Math.sin(pose.heading());
        double lensY = pose.y() + BallGeometry.CAM_FORWARD_IN * Math.sin(pose.heading())
                + BallGeometry.CAM_LEFT_IN * Math.cos(pose.heading());
        int startTracks = tracks.size();
        List<double[]> pairs = new ArrayList<>(); // {normalised distance, track, detection}
        for (int t = 0; t < startTracks; t++) {
            double[] track = tracks.get(t);
            for (int i = 0; i < dets.size(); i++) {
                double d = distance(track[0] / track[2], track[1] / track[2], dets.get(i), lensX, lensY, radiusIn);
                if (d < 1) {
                    pairs.add(new double[] {d, t, i});
                }
            }
        }
        Collections.sort(pairs, new Comparator<double[]>() {
            @Override
            public int compare(double[] a, double[] b) {
                return Double.compare(a[0], b[0]);
            }
        });
        boolean[] trackUsed = new boolean[startTracks];
        boolean[] detUsed = new boolean[dets.size()];
        int[] assigned = new int[startTracks];
        for (double[] pair : pairs) {
            int t = (int) pair[1];
            int i = (int) pair[2];
            if (trackUsed[t] || detUsed[i]) {
                continue;
            }
            trackUsed[t] = true;
            detUsed[i] = true;
            assigned[t] = i;
        }
        // One track never takes two detections of one frame (above). If a frame shows two detections a ball apart
        // that both match one track, and the second starts a new track, the old track was two balls merged (the
        // detector drew one box round both): it restarts at its own detection (keeping its hit count) instead of
        // averaging the merged position in.
        boolean[] split = new boolean[startTracks];
        for (double[] pair : pairs) {
            int t = (int) pair[1];
            int other = (int) pair[2];
            if (trackUsed[t] && !detUsed[other] && other != assigned[t]) {
                double[] mine = dets.get(assigned[t]);
                double[] theirs = dets.get(other);
                if (Math.hypot(mine[0] - theirs[0], mine[1] - theirs[1]) >= SPLIT_SHARE * 2 * radiusIn) {
                    split[t] = true;
                }
            }
        }
        for (int t = 0; t < startTracks; t++) {
            if (!trackUsed[t]) {
                continue;
            }
            double[] track = tracks.get(t);
            double[] det = dets.get(assigned[t]);
            if (split[t]) {
                splits++;
                track[0] = det[0] * track[2];
                track[1] = det[1] * track[2];
                track[3] = det[2] * track[2];
                // The merged box's ratios go too: the restarted track starts its ratio means afresh.
                track[4] = 0;
                track[5] = 0;
                track[6] = 0;
                track[7] = 0;
            }
            track[0] += det[0];
            track[1] += det[1];
            track[2] += 1;
            track[3] += det[2];
            addRatios(track, det);
        }
        for (int i = 0; i < dets.size(); i++) {
            if (!detUsed[i]) {
                double[] d = dets.get(i);
                double[] track = {d[0], d[1], 1, d[2], 0, 0, 0, 0};
                addRatios(track, d);
                tracks.add(track);
            }
        }
    }

    /** Adds a detection's finite box ratios (det[3] rw, det[4] rh) to a track's sums and counts. */
    private static void addRatios(double[] track, double[] det) {
        if (Double.isFinite(det[3])) {
            track[4] += det[3];
            track[5] += 1;
        }
        if (Double.isFinite(det[4])) {
            track[6] += det[4];
            track[7] += 1;
        }
    }

    /**
     * The detection's offset from (mx, my) as a share of the match tolerance (under 1 = the same ball): across the
     * line of sight from the lens against MATCH_IN, along it against max(MATCH_IN, the range a MATCH_DEG ty change
     * makes at the detection's range).
     */
    private static double distance(double mx, double my, double[] det, double lensX, double lensY,
                                   double radiusIn) {
        double rx = det[0] - lensX;
        double ry = det[1] - lensY;
        double range = Math.hypot(rx, ry);
        double ox = det[0] - mx;
        double oy = det[1] - my;
        if (range < 1e-6) {
            return Math.hypot(ox, oy) / MATCH_IN;
        }
        double ux = rx / range;
        double uy = ry / range;
        double along = ox * ux + oy * uy;
        double across = -ox * uy + oy * ux;
        double h = BallGeometry.CAM_HEIGHT_IN - radiusIn;
        // d(range)/d(depression angle) = (range^2 + h^2) / h.
        double alongTol = Math.max(MATCH_IN, (range * range + h * h) / Math.max(h, 1e-6)
                * Math.toRadians(LimelightBallFinder.MATCH_DEG));
        return Math.hypot(across / MATCH_IN, along / alongTol);
    }

    /** The balls so far: each track's mean, kept once seen in MIN_SEEN_FRAMES frames (after MIN_FRAMES frames). */
    public List<FloorBall> balls() {
        List<FloorBall> out = new ArrayList<>();
        for (double[] t : tracks()) {
            out.add(new FloorBall(t[0], t[1]));
        }
        return out;
    }

    /**
     * The kept tracks as {x, y, hits, mean confidence, mean box rw, mean box rh}, in the order first seen. The box
     * ratios (LimelightBallFinder.split) are means over the detections that had one; NaN if none did.
     */
    public List<double[]> tracks() {
        List<double[]> out = new ArrayList<>();
        if (frames < LimelightBallFinder.MIN_FRAMES) {
            return out;
        }
        int need = Math.max(1, MIN_SEEN_FRAMES);
        for (double[] t : tracks) {
            if (t[2] >= need) {
                out.add(new double[] {t[0] / t[2], t[1] / t[2], t[2], t[3] / t[2],
                        t[5] > 0 ? t[4] / t[5] : Double.NaN, t[7] > 0 ? t[6] / t[7] : Double.NaN});
            }
        }
        return out;
    }

    /** Frames accepted (not blurred, not too old). */
    public int frames() {
        return frames;
    }

    public int blurred() {
        return blurred;
    }

    public int tooOld() {
        return tooOld;
    }

    /** Detections placed on the floor in accepted frames. */
    public int boxes() {
        return boxes;
    }
}
