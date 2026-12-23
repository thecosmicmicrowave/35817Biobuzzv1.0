package org.firstinspires.ftc.teamcode.field;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.Collections;
import java.util.List;

public class NavigatorTest {

    private static final double S = Field.SIZE_IN;
    private static final int SAMPLES = 200;

    private double[] saved;

    @Before
    public void setUp() {
        saved = FieldObstacles.save();
        FieldObstacles.useDefaults();
    }

    @After
    public void tearDown() {
        FieldObstacles.restore(saved);
    }

    @Test
    public void aClearLineIsOneLeg() {
        List<double[]> legs = Navigator.route(114, 22, 127, 22, Math.PI, Alliance.BLUE);
        assertEquals(1, legs.size());
        assertEquals(127, legs.get(0)[0], 1e-9);
    }

    @Test
    public void fromOutsideTheRailToUnderTheHiveGoesAroundTheRailsEnd() {
        // Facing 90 from right of the rail to under the hive: the straight line crosses the rail; the route bends
        // round its bottom end.
        List<double[]> legs = Navigator.route(115, 35, 82, 70, Math.PI / 2, Alliance.BLUE);
        assertNotNull(legs);
        assertTrue("more than one leg", legs.size() > 1);
        assertLegsClear(115, 35, legs, Math.PI / 2);
    }

    @Test
    public void aRouteNeverCrossesTheCentreLine() {
        // Under the hive near the centre line, to the far side of flower 1: legs keep the footprint on our half.
        List<double[]> legs = Navigator.route(82, 70, 79.4871, 11.0225, Math.toRadians(270), Alliance.BLUE);
        assertNotNull(legs);
        double x = 82;
        double y = 70;
        double[] corners = new double[8];
        for (double[] p : legs) {
            for (int s = 0; s <= SAMPLES; s++) {
                double t = (double) s / SAMPLES;
                Field.footprintCorners(x + (p[0] - x) * t, y + (p[1] - y) * t, Math.toRadians(270), corners);
                for (int i = 0; i < 8; i += 2) {
                    assertTrue("footprint x " + corners[i], corners[i] >= Math.min(S / 2, 79.4871 - 8.06) - 1e-9);
                }
            }
            x = p[0];
            y = p[1];
        }
    }

    @Test
    public void aTargetOnAnObstacleHasNoRoute() {
        assertNull(Navigator.route(115, 35, 95.4, 70, Math.PI / 2, Alliance.BLUE));
    }

    @Test
    public void extraBoxesAreAvoided() {
        // A ball box right on the straight line: the route goes round it.
        List<double[]> plain = Navigator.route(100, 30, 128, 30, 0, Alliance.BLUE);
        assertEquals(1, plain.size());
        List<double[]> round = Navigator.route(100, 30, 128, 30, 0, Alliance.BLUE,
                Collections.singletonList(new double[] {116, 120, 28, 32}));
        assertNotNull(round);
        assertTrue(round.size() > 1);
    }

    @Test
    public void redIsBlueTurned180() {
        List<double[]> blue = Navigator.route(115, 35, 82, 70, Math.PI / 2, Alliance.BLUE);
        List<double[]> red = Navigator.route(S - 115, S - 35, S - 82, S - 70, -Math.PI / 2, Alliance.RED);
        assertEquals(blue.size(), red.size());
        for (int i = 0; i < blue.size(); i++) {
            assertEquals(S - blue.get(i)[0], red.get(i)[0], 1e-9);
            assertEquals(S - blue.get(i)[1], red.get(i)[1], 1e-9);
        }
    }

    @Test
    public void crossesIgnoresTouching() {
        double[] box = {0, 10, 0, 10};
        assertTrue(Navigator.crosses(-5, 5, 15, 5, box));
        assertFalse(Navigator.crosses(-5, 10, 15, 10, box));
        assertFalse(Navigator.crosses(-5, 15, 15, 15, box));
    }

    private static void assertLegsClear(double x, double y, List<double[]> legs, double heading) {
        for (double[] p : legs) {
            for (int s = 0; s <= SAMPLES; s++) {
                double t = (double) s / SAMPLES;
                double px = x + (p[0] - x) * t;
                double py = y + (p[1] - y) * t;
                assertTrue("walls at (" + px + ", " + py + ")", Field.insideWalls(px, py, heading, 0));
                assertTrue("obstacles at (" + px + ", " + py + ")", Field.clearOfObstacles(px, py, heading));
            }
            x = p[0];
            y = p[1];
        }
    }
}
