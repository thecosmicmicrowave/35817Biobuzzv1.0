package org.firstinspires.ftc.teamcode.util;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;

import org.junit.Test;

public class PolyFitTest {

    @Test
    public void lineThroughExactPointsIsThatLine() {
        PolyFit fit = PolyFit.fit(new double[] {40, 50, 60, 70}, new double[] {1300, 1400, 1500, 1600}, 1);
        assertNotNull(fit);
        assertEquals(1450, fit.get(55), 1e-6);
        assertEquals(1, fit.degree());
    }

    @Test
    public void lineAveragesNoiseOut() {
        // y = 10x + 900 with +-20 noise that cancels in pairs.
        double[] x = {40, 45, 50, 55, 60, 65, 70, 75};
        double[] y = new double[x.length];
        for (int i = 0; i < x.length; i++) {
            y[i] = 10 * x[i] + 900 + (i % 2 == 0 ? 20 : -20);
        }
        PolyFit fit = PolyFit.fit(x, y, 1);
        assertNotNull(fit);
        // Interpolation would hit the noisy 1320 at 40; the fit stays near the true 1300.
        assertEquals(1500, fit.get(60), 15);
        assertEquals(1300, fit.get(40), 25);
    }

    @Test
    public void quadraticThroughExactPointsIsThatCurve() {
        double[] x = {30, 40, 50, 60, 70};
        double[] y = new double[x.length];
        for (int i = 0; i < x.length; i++) {
            y[i] = 0.2 * x[i] * x[i] - 3 * x[i] + 1200;
        }
        PolyFit fit = PolyFit.fit(x, y, 2);
        assertNotNull(fit);
        assertEquals(0.2 * 55 * 55 - 3 * 55 + 1200, fit.get(55), 1e-6);
    }

    @Test
    public void keysPastTheEndsClamp() {
        PolyFit fit = PolyFit.fit(new double[] {40, 70}, new double[] {1300, 1600}, 1);
        assertNotNull(fit);
        assertEquals(1300, fit.get(10), 1e-6);
        assertEquals(1600, fit.get(200), 1e-6);
        assertEquals(1300, fit.get(Double.NaN), 1e-6);
    }

    @Test
    public void tooFewPointsOrOneDistanceCannotBeFitted() {
        assertNull(PolyFit.fit(new double[] {50}, new double[] {1400}, 1));
        assertNull(PolyFit.fit(new double[] {50, 60}, new double[] {1400, 1500}, 2));
        assertNull(PolyFit.fit(new double[] {50, 50, 50}, new double[] {1400, 1410, 1390}, 1));
        assertNull(PolyFit.fit(new double[] {50, Double.NaN}, new double[] {1400, 1500}, 1));
        assertNull(PolyFit.fit(new double[] {50, 60}, new double[] {1400, 1500}, -1));
    }
}
