package org.firstinspires.ftc.teamcode.vision;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.field.HiveCell;
import org.firstinspires.ftc.teamcode.shooter.ShotSolver;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.Arrays;

/**
 * Gravity-only hive geometry (telemetry since the judge went to visibility): world height and the elevation of each
 * tag axis need just the camera's 45 deg pitch (robot level, turret without roll), never the robot heading or turret
 * angle. Synthetic readings are made from a known world cell pose seen from many robot headings and turret angles;
 * the numbers must be the same for all of them, with no pose given. Hand-worked anchors pin the axis conventions.
 */
public class HiveGeometryTest {

    private static final double EPS = 1e-6;
    private static final double S45 = Math.sqrt(0.5);
    /** Tag-row centre of a cell relative to its seesaw pivot point, when level: along the beam, and up. */
    private static final double CELL_OFFSET_IN = 13.25;
    private static final double CELL_UP_IN = 6;
    private static final double PIVOT_Z_IN = 22;
    /** Tag faces leaning so the tag-up axis is 31 deg above horizontal, as on the robot (Hive Camera Test data). */
    private static final double LEAN_DEG = -59;

    private double[] saved;

    @Before
    public void setUp() {
        saved = new double[] {HiveGeometry.CAM_PITCH_UP_DEG, HiveGeometry.CAM_FORWARD_IN, HiveGeometry.CAM_LEFT_IN,
                HiveGeometry.CAM_HEIGHT_IN};
        HiveGeometry.CAM_PITCH_UP_DEG = 45;
        HiveGeometry.CAM_FORWARD_IN = 5.5;
        HiveGeometry.CAM_LEFT_IN = 1.8;
        HiveGeometry.CAM_HEIGHT_IN = 12.8;
    }

    @After
    public void tearDown() {
        HiveGeometry.CAM_PITCH_UP_DEG = saved[0];
        HiveGeometry.CAM_FORWARD_IN = saved[1];
        HiveGeometry.CAM_LEFT_IN = saved[2];
        HiveGeometry.CAM_HEIGHT_IN = saved[3];
    }

    // ---------------------------------------------------------------- hand-worked anchors (conventions)

    @Test
    public void cameraYawIsHeadingPlusTurret() {
        assertEquals(0, HiveGeometry.cameraYawDeg(0, 0), EPS);
        assertEquals("turret 180 faces the robot's back", 180, HiveGeometry.cameraYawDeg(0, 180), EPS);
        assertEquals("turret 90 = robot left = +y at heading 0", 90, HiveGeometry.cameraYawDeg(0, 90), EPS);
        assertEquals(180, HiveGeometry.cameraYawDeg(Math.PI / 2, 90), EPS);
    }

    @Test
    public void cameraPositionFollowsTheTurret() {
        double t = ShotSolver.TURRET_OFFSET_FORWARD_IN;
        assertVec("turret forward along +x", new double[] {72 + t + 5.5, 72 + 1.8, 12.8},
                HiveGeometry.cameraPosition(72, 72, 0, 0));
        assertVec("turret back", new double[] {72 + t - 5.5, 72 - 1.8, 12.8},
                HiveGeometry.cameraPosition(72, 72, 0, 180));
        assertVec("turret left (+y)", new double[] {72 + t - 1.8, 72 + 5.5, 12.8},
                HiveGeometry.cameraPosition(72, 72, 0, 90));
    }

    @Test
    public void cameraAxesInTheWorld() {
        assertVec("lens at yaw 0", new double[] {S45, 0, S45}, HiveGeometry.toWorld(0, 1, 0, 0));
        assertVec("lens at yaw 180", new double[] {-S45, 0, S45}, HiveGeometry.toWorld(0, 1, 0, 180));
        assertVec("right at yaw 180 is +y", new double[] {0, 1, 0}, HiveGeometry.toWorld(1, 0, 0, 180));
        assertVec("camera up at yaw 0", new double[] {-S45, 0, S45}, HiveGeometry.toWorld(0, 0, 1, 0));
    }

    @Test
    public void elevationNeedsOnlyTheCameraPitch() {
        assertEquals("lens axis", 45, HiveGeometry.elevationDeg(0, 1, 0), EPS);
        assertEquals("camera up", 45, HiveGeometry.elevationDeg(0, 0, 1), EPS);
        assertEquals("camera right stays level", 0, HiveGeometry.elevationDeg(1, 0, 0), EPS);
        assertEquals("camera down-forward", -45, HiveGeometry.elevationDeg(0, S45 - S45, -1), EPS);
    }

    @Test
    public void aTagStraightAheadLeansBackWithTheLens() {
        // Frontal tag (R = identity in OpenCV axes) 36 in down the lens axis.
        TagReading r = HiveGeometry.locate(TagReading.fromRawPose(42, 0, 0, 36, identity(), null, 0, 0, 0, 90),
                Double.NaN, Double.NaN, Double.NaN, Double.NaN);
        assertEquals(36, r.rangeIn(), EPS);
        assertEquals(12.8 + 36 * S45, r.worldHeightIn, EPS);
        assertEquals("tag up = camera up", 45, r.elevUpDeg, EPS);
        assertEquals("tag right = camera right", 0, r.elevRightDeg, EPS);
        assertEquals("face looks down at the camera", -45, r.elevNormalDeg, EPS);
    }

    @Test
    public void tagRolledInTheImageShowsOnTheRightAxis() {
        // Level camera; the tag tops lean 10 deg to the camera's right, so the tag's right end dips 10 deg.
        HiveGeometry.CAM_PITCH_UP_DEG = 0;
        double c = Math.cos(Math.toRadians(10));
        double s = Math.sin(Math.toRadians(10));
        double[] rollInImage = {c, -s, 0, s, c, 0, 0, 0, 1};
        TagReading r = HiveGeometry.locate(TagReading.fromRawPose(42, 0, 0, 30, rollInImage, null, 0, 0, 0, 90),
                Double.NaN, Double.NaN, Double.NaN, Double.NaN);
        assertEquals(80, r.elevUpDeg, 1e-9);
        assertEquals(-10, r.elevRightDeg, 1e-9);
        assertEquals(0, r.elevNormalDeg, 1e-9);
    }

    @Test
    public void tagRowCenterIsUsedForRangeAndHeight() {
        TagReading r = TagReading.fromRawPose(42, 0, 0, 40, identity(), HiveGeometry.TAG_ROW_CENTER, 0, 0, 0, 90);
        assertEquals("row is 5.62 in nearer than the origin", 40 - 5.622, r.y, 1e-6);
        assertEquals("row is 7.19 in below the origin", -7.1874, r.z, 1e-6);
    }

    @Test
    public void headingAndTurretDoNotChangeHeightOrElevation() {
        TagReading raw = TagReading.fromRawPose(42, 3, -5, 40, rotation(), HiveGeometry.TAG_ROW_CENTER, 0, 0, 0, 90);
        TagReading none = HiveGeometry.locate(raw, Double.NaN, Double.NaN, Double.NaN, Double.NaN);
        for (double[] pose : new double[][] {{145.5, 129.2, Math.toRadians(275), 180}, {20, 20, 0, 0},
                {72, 72, 1, -90}}) {
            TagReading r = HiveGeometry.locate(raw, pose[0], pose[1], pose[2], pose[3]);
            assertEquals(none.worldHeightIn, r.worldHeightIn, EPS);
            assertEquals(none.elevUpDeg, r.elevUpDeg, EPS);
            assertEquals(none.elevRightDeg, r.elevRightDeg, EPS);
            assertEquals(none.elevNormalDeg, r.elevNormalDeg, EPS);
        }
        assertTrue("x, y only with a pose", Double.isNaN(none.worldX));
    }

    // ---------------------------------------------------------------- many viewpoints, no pose, same answer

    /** Robot x, y, heading deg, turret offset from aiming straight at the cell (deg). Blue side of the hive. */
    private static final double[][] BLUE_SIDE_VIEWS = {
            {120, 84, 180, 0},       // straight on
            {118, 118, 180, 0},      // 45 deg off to one side
            {118, 50, 180, 0},       // 45 deg off to the other side
            {100, 84, 90, 0},        // close (looking up steeply), robot turned, turret makes up for it
            {135, 75, -90, 0},       // far
            {120, 84, 180, 25},      // turret not pointed at the cell
            {120, 84, 180, -25},
            {125, 95, 30, 10},       // turret swung far round
    };

    /** From the +y side, for tags that face +y. */
    private static final double[][] PLUS_Y_SIDE_VIEWS = {
            {85, 120, -90, 0},
            {115, 115, -90, 0},
            {55, 115, 0, 0},
            {85, 135, 180, 15},
            {85, 110, 90, -20},
    };

    /** How the tags sit on the cells, which tag axis shows the tilt, and the views that can see them. */
    private enum Mount {
        /** Faces +x (along the pivot): tipping turns the tags in their own plane, the right axis shows it. */
        ALONG_PIVOT(BLUE_SIDE_VIEWS),
        /** Faces +y, upright (across the pivot): the face normal shows it (tag up is near vertical, no sign). */
        ACROSS_UPRIGHT(PLUS_Y_SIDE_VIEWS),
        /** Faces +y, leaning so tag up is 31 deg above horizontal: tag up shows it. */
        ACROSS_LEANING(PLUS_Y_SIDE_VIEWS);

        final double[][] views;

        Mount(double[][] views) {
            this.views = views;
        }
    }

    @Test
    public void everyViewGivesTheSameHeightAndElevations() {
        for (Mount mount : Mount.values()) {
            for (double tilt : new double[] {12, -12, 3}) {
                for (HiveCell which : HiveCell.values()) {
                    Cell truth = cell(which, tilt, mount);
                    for (double[] v : mount.views) {
                        TagReading r = view(truth, v);
                        String at = mount + " " + Arrays.toString(v) + " " + which + " tilt " + tilt;
                        assertEquals("height " + at, truth.center[2], r.worldHeightIn, 1e-6);
                        assertEquals("up " + at, elevation(neg(truth.oy)), r.elevUpDeg, 1e-6);
                        assertEquals("right " + at, elevation(truth.ox), r.elevRightDeg, 1e-6);
                        assertEquals("normal " + at, elevation(neg(truth.oz)), r.elevNormalDeg, 1e-6);
                    }
                }
            }
        }
    }

    // ---------------------------------------------------------------- generator

    /** A cell's tag-row centre (world) and its cluster axes (AprilTag: x right along the row, y down, z into tags). */
    private static final class Cell {
        final int id;
        final double[] center;
        final double[] ox;
        final double[] oy;
        final double[] oz;

        Cell(int id, double[] center, double[] ox, double[] oy, double[] oz) {
            this.id = id;
            this.center = center;
            this.ox = ox;
            this.oy = oy;
            this.oz = oz;
        }
    }

    /** A blue cell with the seesaw turned tiltDeg about +x (right hand: + raises the +y end, cell A). */
    private static Cell cell(HiveCell which, double tiltDeg, Mount mount) {
        double cx = Field.cellX(Alliance.BLUE, which);
        double d = Field.cellY(Alliance.BLUE, which) - Field.SIZE_IN / 2;
        double side = Math.signum(d) * CELL_OFFSET_IN;
        double th = Math.toRadians(tiltDeg);
        double[] center = {cx, Field.SIZE_IN / 2 + side * Math.cos(th) - CELL_UP_IN * Math.sin(th),
                PIVOT_Z_IN + side * Math.sin(th) + CELL_UP_IN * Math.cos(th)};
        double[] outward = mount == Mount.ALONG_PIVOT ? new double[] {1, 0, 0} : new double[] {0, 1, 0};
        double[] oz = neg(outward);
        double[] oy = {0, 0, -1};
        double[] ox = cross(oy, oz);
        if (mount == Mount.ACROSS_LEANING) {
            double lean = Math.toRadians(LEAN_DEG);
            ox = rotX(ox, lean);
            oy = rotX(oy, lean);
            oz = rotX(oz, lean);
        }
        return new Cell(TipJudge.firstId(Alliance.BLUE, which), center, rotX(ox, th), rotX(oy, th), rotX(oz, th));
    }

    /** The camera's raw reading (OpenCV axes, as rawPose gives it) from view v, placed with NO pose at all. */
    private static TagReading view(Cell cell, double[] v) {
        double heading = Math.toRadians(v[2]);
        double[] axis = {v[0] + ShotSolver.TURRET_OFFSET_FORWARD_IN * Math.cos(heading),
                v[1] + ShotSolver.TURRET_OFFSET_FORWARD_IN * Math.sin(heading)};
        double bearing = Math.toDegrees(Math.atan2(cell.center[1] - axis[1], cell.center[0] - axis[0]));
        double turret = bearing - v[2] + v[3];
        double psi = Math.toRadians(v[2] + turret);
        double ph = Math.toRadians(45);
        double[] fwd = {Math.cos(ph) * Math.cos(psi), Math.cos(ph) * Math.sin(psi), Math.sin(ph)};
        double[] right = {Math.sin(psi), -Math.cos(psi), 0};
        double[] camUp = cross(right, fwd);
        double[] cam = {axis[0] + 5.5 * Math.cos(psi) - 1.8 * Math.sin(psi),
                axis[1] + 5.5 * Math.sin(psi) + 1.8 * Math.cos(psi), 12.8};
        double[][] cv = {right, neg(camUp), fwd};
        double[] rel = {cell.center[0] - cam[0], cell.center[1] - cam[1], cell.center[2] - cam[2]};
        double[] r = new double[9];
        for (int i = 0; i < 3; i++) {
            r[i * 3] = dot(cv[i], cell.ox);
            r[i * 3 + 1] = dot(cv[i], cell.oy);
            r[i * 3 + 2] = dot(cv[i], cell.oz);
        }
        double tz = dot(cv[2], rel);
        assertTrue("cell must be in front of the lens " + Arrays.toString(v), tz > 0);
        TagReading raw = TagReading.fromRawPose(cell.id, dot(cv[0], rel), dot(cv[1], rel), tz, r, null, 0, 0, 0, 90);
        return HiveGeometry.locate(raw, Double.NaN, Double.NaN, Double.NaN, Double.NaN);
    }

    private static double elevation(double[] v) {
        return Math.toDegrees(Math.asin(v[2]));
    }

    private static double[] identity() {
        return new double[] {1, 0, 0, 0, 1, 0, 0, 0, 1};
    }

    /** Some proper rotation (OpenCV axes). */
    private static double[] rotation() {
        double a = Math.toRadians(20);
        double b = Math.toRadians(-35);
        double[] x = {Math.cos(a), Math.sin(a), 0};
        double[] y = rotX(new double[] {-Math.sin(a), Math.cos(a), 0}, b);
        double[] z = cross(x, y);
        z = new double[] {z[0] / norm(z), z[1] / norm(z), z[2] / norm(z)};
        y = cross(z, x);
        return new double[] {x[0], y[0], z[0], x[1], y[1], z[1], x[2], y[2], z[2]};
    }

    private static double norm(double[] v) {
        return Math.sqrt(dot(v, v));
    }

    private static double[] rotX(double[] v, double th) {
        double c = Math.cos(th);
        double s = Math.sin(th);
        return new double[] {v[0], v[1] * c - v[2] * s, v[1] * s + v[2] * c};
    }

    private static double[] neg(double[] v) {
        return new double[] {-v[0], -v[1], -v[2]};
    }

    private static double[] cross(double[] a, double[] b) {
        return new double[] {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
    }

    private static double dot(double[] a, double[] b) {
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    }

    private static void assertVec(String message, double[] expected, double[] actual) {
        for (int i = 0; i < 3; i++) {
            assertEquals(message + " [" + i + "]", expected[i], actual[i], 1e-9);
        }
    }
}
