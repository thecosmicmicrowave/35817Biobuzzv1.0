package org.firstinspires.ftc.teamcode.shooter;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.util.PolyFit;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

public class ShotTableTest {

    private double savedRpmScale;
    private double savedLaunchHeight;
    private double savedCellHeight;
    private double[] savedFlightKeys;
    private double[] savedFlightValues;

    private double[] savedCells;
    private boolean savedQuartic;

    @Before
    public void setUp() {
        savedCells = new double[] {Field.BLUE_CELL_A_X, Field.BLUE_CELL_A_Y, Field.BLUE_CELL_B_X_OFFSET,
                Field.BLUE_CELL_B_Y_OFFSET};
        savedRpmScale = ShotTable.RPM_SCALE;
        savedLaunchHeight = ShotTable.LAUNCH_HEIGHT_IN;
        savedCellHeight = ShotTable.CELL_HEIGHT_IN;
        int points = ShotTable.FLIGHT_S.size();
        savedFlightKeys = new double[points];
        savedFlightValues = new double[points];
        for (int i = 0; i < points; i++) {
            savedFlightKeys[i] = ShotTable.FLIGHT_S.keyAt(i);
            savedFlightValues[i] = ShotTable.FLIGHT_S.valueAt(i);
        }
        savedQuartic = ShotTable.QUARTIC_FIT;
        ShotTable.QUARTIC_FIT = false; // tests below check RPM_FIT_DEGREE / HOOD_FIT_DEGREE on their own
        ShotTable.RPM_SCALE = 1.0;
        ShotTable.LAUNCH_HEIGHT_IN = 12.5;
        ShotTable.CELL_HEIGHT_IN = 59.5;
        ShotTable.FLIGHT_S.clear();
    }

    @After
    public void tearDown() {
        Field.BLUE_CELL_A_X = savedCells[0];
        Field.BLUE_CELL_A_Y = savedCells[1];
        Field.BLUE_CELL_B_X_OFFSET = savedCells[2];
        Field.BLUE_CELL_B_Y_OFFSET = savedCells[3];
        ShotTable.QUARTIC_FIT = savedQuartic;
        ShotTable.RPM_SCALE = savedRpmScale;
        ShotTable.LAUNCH_HEIGHT_IN = savedLaunchHeight;
        ShotTable.CELL_HEIGHT_IN = savedCellHeight;
        ShotTable.FLIGHT_S.clear();
        for (int i = 0; i < savedFlightKeys.length; i++) {
            ShotTable.FLIGHT_S.put(savedFlightKeys[i], savedFlightValues[i]);
        }
    }

    @Test
    public void quarticFitIsOnByDefaultAndSwitchesBothCurves() {
        assertTrue(savedQuartic); // the default, before setUp turned it off
        int savedRpmDegree = ShotTable.RPM_FIT_DEGREE;
        int savedHoodDegree = ShotTable.HOOD_FIT_DEGREE;
        try {
            ShotTable.RPM_FIT_DEGREE = 0;
            ShotTable.HOOD_FIT_DEGREE = 0;
            ShotTable.QUARTIC_FIT = false;
            assertNull(ShotTable.rpmFit());
            assertNull(ShotTable.hoodFit());

            ShotTable.QUARTIC_FIT = true;
            assertEquals(4, ShotTable.rpmDegree());
            assertEquals(4, ShotTable.hoodDegree());
            assertNotNull(ShotTable.rpmFit());
            assertNotNull(ShotTable.hoodFit());
            double d = 47.5;
            assertEquals(ShotTable.rpmFit().get(d), ShotTable.rpm(d), 1e-9);
            assertEquals(ShotTable.hoodFit().get(d), ShotTable.hood(d), 1e-9);

            ShotTable.QUARTIC_FIT = false;
            assertNull(ShotTable.rpmFit());
            assertEquals(ShotTable.rpmTable().get(d), ShotTable.rpm(d), 1e-9);
        } finally {
            ShotTable.QUARTIC_FIT = true;
            ShotTable.RPM_FIT_DEGREE = savedRpmDegree;
            ShotTable.HOOD_FIT_DEGREE = savedHoodDegree;
        }
    }

    @Test
    public void physicsFlightTimeOfARealShot() {
        // 60 in out, 47 in up: sqrt(2 * 76.2 / 386.09) = 0.628 s.
        assertEquals(0.628, ShotTable.physicsFlightTimeS(60), 1e-3);
        assertTrue(ShotTable.physicsFlightTimeS(70) > ShotTable.physicsFlightTimeS(50));
    }

    @Test
    public void physicsFlightTimeOfANaNInputIsZero() {
        assertEquals(0.0, ShotTable.physicsFlightTimeS(Double.NaN), 0.0);
        assertEquals(0.0, ShotTable.physicsFlightTimeS(0), 0.0);
    }

    @Test
    public void rpmAppliesTheScale() {
        double base = ShotTable.rpm(60.7);
        assertTrue("table rpm " + base, base > 0);
        ShotTable.RPM_SCALE = 0.9;
        assertEquals(base * 0.9, ShotTable.rpm(60.7), 1e-9);
    }

    @Test
    public void flightTimePrefersTheTableWhenItHasPoints() {
        ShotTable.FLIGHT_S.put(60.7, 0.77);
        assertEquals(0.77, ShotTable.flightTimeS(60.7), 1e-9);
    }

    @Test
    public void flightTimeFallsBackToPhysicsWhileTheTableIsEmpty() {
        assertTrue(ShotTable.FLIGHT_S.isEmpty());
        assertEquals(ShotTable.physicsFlightTimeS(60.7), ShotTable.flightTimeS(60.7), 1e-9);
    }

    @Test
    public void fitDegreeZeroInterpolatesAndOneFitsALine() {
        int savedRpm = ShotTable.RPM_FIT_DEGREE;
        int savedHood = ShotTable.HOOD_FIT_DEGREE;
        try {
            ShotTable.RPM_FIT_DEGREE = 0;
            ShotTable.HOOD_FIT_DEGREE = 0;
            assertNull(ShotTable.rpmFit());
            double lo = ShotTable.rpmTable().keyAt(0);
            double hi = ShotTable.rpmTable().keyAt(ShotTable.rpmTable().size() - 1);
            double mid = (lo + hi) / 2;
            assertEquals(ShotTable.rpmTable().get(mid), ShotTable.rpm(mid), 1e-9);

            ShotTable.RPM_FIT_DEGREE = 1;
            ShotTable.HOOD_FIT_DEGREE = 1;
            PolyFit rpm = ShotTable.rpmFit();
            PolyFit hood = ShotTable.hoodFit();
            assertNotNull(rpm);
            assertNotNull(hood);
            assertEquals(rpm.get(mid), ShotTable.rpm(mid), 1e-9);
            assertEquals(hood.get(mid), ShotTable.hood(mid), 1e-9);
            // Clamped past the tuned distances, like the table.
            assertEquals(rpm.get(hi), ShotTable.rpm(hi + 50), 1e-9);
            assertEquals(ShotTable.POINTS.size(), ShotTable.fitMisses().size());
            assertTrue(ShotTable.fitMisses().get(0).contains("miss"));
        } finally {
            ShotTable.RPM_FIT_DEGREE = savedRpm;
            ShotTable.HOOD_FIT_DEGREE = savedHood;
        }
    }

    @Test
    public void movingTheGoalMeasuresEveryPointAgainFromItsSpot() {
        double savedX = Field.BLUE_CELL_A_X;
        double savedY = Field.BLUE_CELL_A_Y;
        try {
            ShotTable.Point first = ShotTable.POINTS.get(0);
            Field.BLUE_CELL_A_X = 89;
            Field.BLUE_CELL_A_Y = 84;
            double before = Math.hypot(89 - first.x, 84 - first.y);
            assertEquals(first.rpm, ShotTable.rpmTable().get(before) , 1e-9);
            Field.BLUE_CELL_A_Y = 76;
            double after = Math.hypot(89 - first.x, 76 - first.y);
            assertTrue(after > before + 3);
            assertEquals(first.rpm, ShotTable.rpmTable().get(after), 1e-9);
            assertEquals(first.hood, ShotTable.hoodTable().get(after), 1e-9);
        } finally {
            Field.BLUE_CELL_A_X = savedX;
            Field.BLUE_CELL_A_Y = savedY;
        }
    }
}
