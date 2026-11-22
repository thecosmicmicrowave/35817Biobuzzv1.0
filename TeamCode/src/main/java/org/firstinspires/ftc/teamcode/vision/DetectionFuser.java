package org.firstinspires.ftc.teamcode.vision;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;

/**
 * Fuses detector boxes from several camera frames into balls, in camera angles (tx, ty degrees). Matching in angles,
 * not field inches, keeps one ball one ball: a low camera turns a small box jitter into inches of range at distance.
 * Each frame, every track takes at most one detection (nearest pairs first, within matchDeg of the track's mean);
 * leftovers start new tracks. Tracks seen in fewer than minHits frames (one-frame false positives) are dropped.
 */
public final class DetectionFuser {

    private DetectionFuser() {
    }

    /** Frames needed to keep a track: fraction of the frames read, rounded up, at least 1. */
    public static int minHits(int frames, double fraction) {
        return Math.max(1, (int) Math.ceil(frames * fraction - 1e-9));
    }

    /**
     * @param frames each frame's detections as {tx, ty} degrees, optionally {tx, ty, confidence[, box rw, box rh]}
     * @return each kept ball's mean {tx, ty, hits, confidence, box rw, box rh} (hits = frames it was seen in;
     *     confidence = the mean of its detections', 0 if none given; box rw, rh = the means of its detections'
     *     finite box ratios, NaN if none)
     */
    public static List<double[]> fuse(List<List<double[]>> frames, double matchDeg, int minHits) {
        // {sumTx, sumTy, hits, sumConfidence, sumRw, rwCount, sumRh, rhCount}
        List<double[]> tracks = new ArrayList<>();
        for (List<double[]> frame : frames) {
            int startTracks = tracks.size();
            List<double[]> pairs = new ArrayList<>(); // {distance, track, detection}
            for (int t = 0; t < startTracks; t++) {
                double[] track = tracks.get(t);
                for (int i = 0; i < frame.size(); i++) {
                    double[] det = frame.get(i);
                    double dist = Math.hypot(track[0] / track[2] - det[0], track[1] / track[2] - det[1]);
                    if (dist <= matchDeg) {
                        pairs.add(new double[] {dist, t, i});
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
            boolean[] detUsed = new boolean[frame.size()];
            for (double[] pair : pairs) {
                int t = (int) pair[1];
                int i = (int) pair[2];
                if (trackUsed[t] || detUsed[i]) {
                    continue;
                }
                trackUsed[t] = true;
                detUsed[i] = true;
                double[] track = tracks.get(t);
                track[0] += frame.get(i)[0];
                track[1] += frame.get(i)[1];
                track[2] += 1;
                track[3] += confidence(frame.get(i));
                addRatios(track, frame.get(i));
            }
            for (int i = 0; i < frame.size(); i++) {
                if (!detUsed[i]) {
                    double[] track = {frame.get(i)[0], frame.get(i)[1], 1, confidence(frame.get(i)), 0, 0, 0, 0};
                    addRatios(track, frame.get(i));
                    tracks.add(track);
                }
            }
        }
        List<double[]> balls = new ArrayList<>();
        int need = Math.max(1, minHits);
        for (double[] track : tracks) {
            if (track[2] >= need) {
                balls.add(new double[] {track[0] / track[2], track[1] / track[2], track[2], track[3] / track[2],
                        track[5] > 0 ? track[4] / track[5] : Double.NaN,
                        track[7] > 0 ? track[6] / track[7] : Double.NaN});
            }
        }
        return balls;
    }

    private static double confidence(double[] detection) {
        return detection.length > 2 ? detection[2] : 0;
    }

    /** Adds a detection's finite box ratios ([3] rw, [4] rh, if given) to a track's sums and counts. */
    private static void addRatios(double[] track, double[] detection) {
        if (detection.length > 3 && Double.isFinite(detection[3])) {
            track[4] += detection[3];
            track[5] += 1;
        }
        if (detection.length > 4 && Double.isFinite(detection[4])) {
            track[6] += detection[4];
            track[7] += 1;
        }
    }
}
