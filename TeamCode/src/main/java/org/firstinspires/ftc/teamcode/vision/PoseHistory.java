package org.firstinspires.ftc.teamcode.vision;

import com.pedropathing.math.Pose;

/**
 * The robot's recent poses, recorded once a loop (time in ns on the same clock the camera's capture times use:
 * System.nanoTime on the robot). poseAt(t) interpolates between the two records around t (heading the short way
 * round) and clamps to the oldest / newest record outside them. Keeps about HISTORY_MS (and at most CAPACITY
 * records, oldest dropped first). Fixed arrays: recording never allocates.
 */
public final class PoseHistory {

    /** How far back the history reaches, ms (the camera's latency is ~0.1-0.2 s). */
    public static double HISTORY_MS = 1000;
    /** Most records kept (a 2 ms loop still covers a second). */
    public static final int CAPACITY = 512;
    /** Turn rate and speed at a time are measured over this window around it, ms. */
    public static final double RATE_WINDOW_MS = 40;

    private final long[] t = new long[CAPACITY];
    private final double[] x = new double[CAPACITY];
    private final double[] y = new double[CAPACITY];
    private final double[] h = new double[CAPACITY];
    /** Index of the oldest record. */
    private int first;
    private int size;

    /** Records the pose at timeNs. Older than the newest record = ignored; the same time = replaces it. */
    public void record(long timeNs, Pose pose) {
        if (pose == null) {
            return;
        }
        if (size > 0) {
            int last = index(size - 1);
            if (timeNs < t[last]) {
                return;
            }
            if (timeNs == t[last]) {
                set(last, timeNs, pose);
                return;
            }
        }
        if (size == CAPACITY) {
            first = (first + 1) % CAPACITY;
            size--;
        }
        set(index(size), timeNs, pose);
        size++;
        long keepFrom = timeNs - (long) (HISTORY_MS * 1e6);
        // Drop records older than the window, but keep the one just before it (so the window's start interpolates).
        while (size > 2 && t[index(1)] <= keepFrom) {
            first = (first + 1) % CAPACITY;
            size--;
        }
    }

    private void set(int i, long timeNs, Pose pose) {
        t[i] = timeNs;
        x[i] = pose.x();
        y[i] = pose.y();
        h[i] = pose.heading();
    }

    private int index(int k) {
        return (first + k) % CAPACITY;
    }

    public int size() {
        return size;
    }

    public boolean isEmpty() {
        return size == 0;
    }

    /** Time of the oldest record, ns (0 if empty). */
    public long oldestNs() {
        return size == 0 ? 0 : t[index(0)];
    }

    /** Time of the newest record, ns (0 if empty). */
    public long newestNs() {
        return size == 0 ? 0 : t[index(size - 1)];
    }

    /** The pose at timeNs, interpolated; clamped to the ends; null if nothing is recorded. */
    public Pose poseAt(long timeNs) {
        if (size == 0) {
            return null;
        }
        int k = upper(timeNs);
        if (k == 0) {
            int i = index(0);
            return new Pose(x[i], y[i], h[i]);
        }
        if (k == size) {
            int i = index(size - 1);
            return new Pose(x[i], y[i], h[i]);
        }
        int a = index(k - 1);
        int b = index(k);
        double f = (double) (timeNs - t[a]) / (double) (t[b] - t[a]);
        return new Pose(x[a] + f * (x[b] - x[a]), y[a] + f * (y[b] - y[a]), h[a] + f * wrap(h[b] - h[a]));
    }

    /** The first record index k (0..size) whose time is after timeNs. */
    private int upper(long timeNs) {
        int lo = 0;
        int hi = size;
        while (lo < hi) {
            int mid = (lo + hi) >>> 1;
            if (t[index(mid)] <= timeNs) {
                lo = mid + 1;
            } else {
                hi = mid;
            }
        }
        return lo;
    }

    /** |turn rate| at timeNs, deg/s, over RATE_WINDOW_MS around it (clamped to the records); 0 with one record. */
    public double turnRateDegS(long timeNs) {
        long[] w = window(timeNs);
        if (w == null) {
            return 0;
        }
        Pose a = poseAt(w[0]);
        Pose b = poseAt(w[1]);
        return Math.toDegrees(Math.abs(wrap(b.heading() - a.heading()))) / ((w[1] - w[0]) / 1e9);
    }

    /** Speed at timeNs, in/s, over RATE_WINDOW_MS around it (clamped to the records); 0 with one record. */
    public double speedInS(long timeNs) {
        long[] w = window(timeNs);
        if (w == null) {
            return 0;
        }
        Pose a = poseAt(w[0]);
        Pose b = poseAt(w[1]);
        return Math.hypot(b.x() - a.x(), b.y() - a.y()) / ((w[1] - w[0]) / 1e9);
    }

    /** {from, to} ns: RATE_WINDOW_MS around timeNs, shifted to fit inside the records; null if they span no time. */
    private long[] window(long timeNs) {
        if (size < 2) {
            return null;
        }
        long span = (long) (RATE_WINDOW_MS * 1e6);
        long lo = oldestNs();
        long hi = newestNs();
        long from = timeNs - span / 2;
        long to = from + span;
        if (from < lo) {
            from = lo;
            to = Math.min(hi, lo + span);
        } else if (to > hi) {
            to = hi;
            from = Math.max(lo, hi - span);
        }
        return to > from ? new long[] {from, to} : null;
    }

    private static double wrap(double rad) {
        return Math.atan2(Math.sin(rad), Math.cos(rad));
    }
}
