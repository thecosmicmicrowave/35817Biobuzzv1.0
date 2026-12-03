package org.firstinspires.ftc.teamcode.util;

/**
 * Least-squares polynomial through (x, y) points: the curve with the smallest sum of squared misses, so noise in the
 * points averages out instead of being followed point to point. Keys past the fitted points clamp to the end points'
 * x, so the curve never runs off past the data.
 */
public final class PolyFit {

    private final double[] coefficients;
    private final double center;
    private final double scale;
    private final double minX;
    private final double maxX;

    private PolyFit(double[] coefficients, double center, double scale, double minX, double maxX) {
        this.coefficients = coefficients;
        this.center = center;
        this.scale = scale;
        this.minX = minX;
        this.maxX = maxX;
    }

    /**
     * Fit a polynomial of this degree (1 = straight line, 2 = quadratic). Null when it can't be fitted: fewer than
     * degree + 1 points, fewer than degree + 1 different x values, a degree below 0, or a non-finite point.
     */
    public static PolyFit fit(double[] x, double[] y, int degree) {
        int n = x.length;
        if (degree < 0 || n != y.length || n < degree + 1) {
            return null;
        }
        double min = Double.POSITIVE_INFINITY;
        double max = Double.NEGATIVE_INFINITY;
        for (int i = 0; i < n; i++) {
            if (!Double.isFinite(x[i]) || !Double.isFinite(y[i])) {
                return null;
            }
            min = Math.min(min, x[i]);
            max = Math.max(max, x[i]);
        }
        // Work in t = (x - center) / scale, roughly -1..1, so the normal equations stay well conditioned.
        double center = (min + max) / 2;
        double scale = max > min ? (max - min) / 2 : 1;
        int m = degree + 1;
        double[][] a = new double[m][m + 1];
        for (int i = 0; i < n; i++) {
            double t = (x[i] - center) / scale;
            double[] powers = new double[2 * m - 1];
            powers[0] = 1;
            for (int p = 1; p < powers.length; p++) {
                powers[p] = powers[p - 1] * t;
            }
            for (int r = 0; r < m; r++) {
                for (int c = 0; c < m; c++) {
                    a[r][c] += powers[r + c];
                }
                a[r][m] += powers[r] * y[i];
            }
        }
        double[] solved = solve(a);
        return solved == null ? null : new PolyFit(solved, center, scale, min, max);
    }

    /** Gaussian elimination with partial pivoting on an augmented matrix. Null if singular. */
    private static double[] solve(double[][] a) {
        int m = a.length;
        for (int col = 0; col < m; col++) {
            int pivot = col;
            for (int r = col + 1; r < m; r++) {
                if (Math.abs(a[r][col]) > Math.abs(a[pivot][col])) {
                    pivot = r;
                }
            }
            if (Math.abs(a[pivot][col]) < 1e-9) {
                return null;
            }
            double[] swap = a[col];
            a[col] = a[pivot];
            a[pivot] = swap;
            for (int r = 0; r < m; r++) {
                if (r == col) {
                    continue;
                }
                double f = a[r][col] / a[col][col];
                for (int c = col; c <= m; c++) {
                    a[r][c] -= f * a[col][c];
                }
            }
        }
        double[] out = new double[m];
        for (int r = 0; r < m; r++) {
            out[r] = a[r][m] / a[r][r];
        }
        return out;
    }

    /** The fitted value at x, with x clamped to the fitted points' range. A NaN x returns the value at the low end. */
    public double get(double x) {
        double clamped = Double.isNaN(x) ? minX : Math.max(minX, Math.min(maxX, x));
        double t = (clamped - center) / scale;
        double value = 0;
        for (int p = coefficients.length - 1; p >= 0; p--) {
            value = value * t + coefficients[p];
        }
        return value;
    }

    public int degree() {
        return coefficients.length - 1;
    }

    public double minX() {
        return minX;
    }

    public double maxX() {
        return maxX;
    }
}
