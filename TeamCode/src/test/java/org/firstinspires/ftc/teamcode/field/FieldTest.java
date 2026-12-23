package org.firstinspires.ftc.teamcode.field;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.util.MathUtil;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

public class FieldTest {

    private static final double EPS = 1e-9;
    /** Field size: the expected values follow it. */
    private static final double S = Field.SIZE_IN;

    private double savedBOffset;
    private double savedBYOffset;
    private double savedAX;
    private double savedAY;

    @Before
    public void setUp() {
        savedBOffset = Field.BLUE_CELL_B_X_OFFSET;
        savedBYOffset = Field.BLUE_CELL_B_Y_OFFSET;
        savedAX = Field.BLUE_CELL_A_X;
        savedAY = Field.BLUE_CELL_A_Y;
        Field.BLUE_CELL_B_Y_OFFSET = 0;
        Field.BLUE_CELL_A_X = 84.2;
        Field.BLUE_CELL_A_Y = 86.0;
        Field.BLUE_CELL_B_X_OFFSET = 0;
        Field.SIDE_SWITCH_DEADBAND_IN = 2.0;
        Field.FRAME_MIN_X = 52.5 - (144 - Field.SIZE_IN) / 2;
        Field.FRAME_MAX_X = 91.5 - (144 - Field.SIZE_IN) / 2;
        Field.FRAME_MIN_Y = 47.3 - (144 - Field.SIZE_IN) / 2;
        Field.FRAME_MAX_Y = 96.7 - (144 - Field.SIZE_IN) / 2;
    }

    private static void assertHeading(double expected, double actual) {
        assertEquals(0.0, MathUtil.wrapRadians(expected - actual), EPS);
    }

    @After
    public void tearDown() {
        Field.BLUE_CELL_B_X_OFFSET = savedBOffset;
        Field.BLUE_CELL_B_Y_OFFSET = savedBYOffset;
        Field.BLUE_CELL_A_X = savedAX;
        Field.BLUE_CELL_A_Y = savedAY;
    }

    @Test
    public void wallResetsPutTheFrontBumperOnTheDriversLeftAndRightWalls() {
        Pose blueLeft = Field.wallResetPose(Alliance.BLUE, true);
        assertEquals(Field.ROBOT_FRONT_IN, blueLeft.y(), EPS);
        assertEquals(0, MathUtil.wrapRadians(blueLeft.heading() - Math.toRadians(270)), EPS);
        Pose blueRight = Field.wallResetPose(Alliance.BLUE, false);
        assertEquals(S - Field.ROBOT_FRONT_IN, blueRight.y(), EPS);
        assertEquals(0, MathUtil.wrapRadians(blueRight.heading() - Math.toRadians(90)), EPS);
        Pose redLeft = Field.wallResetPose(Alliance.RED, true);
        assertEquals(S - Field.ROBOT_FRONT_IN, redLeft.y(), EPS);
        assertEquals(0, MathUtil.wrapRadians(redLeft.heading() - Math.toRadians(90)), EPS);
        Pose redRight = Field.wallResetPose(Alliance.RED, false);
        assertEquals(Field.ROBOT_FRONT_IN, redRight.y(), EPS);
        assertEquals(0, MathUtil.wrapRadians(redRight.heading() - Math.toRadians(270)), EPS);
    }

    @Test
    public void cellBXOffsetMovesBlueBAndMirrorsToRedB() {
        Field.BLUE_CELL_B_X_OFFSET = -5;
        assertEquals(84.2, Field.cellX(Alliance.BLUE, HiveCell.A), EPS);
        assertEquals(79.2, Field.cellX(Alliance.BLUE, HiveCell.B), EPS);
        assertEquals(S - 84.2, Field.cellX(Alliance.RED, HiveCell.A), EPS);
        assertEquals(S - 79.2, Field.cellX(Alliance.RED, HiveCell.B), EPS);
    }

    @Test
    public void cellBYOffsetMovesBlueBAndMirrorsToRedB() {
        Field.BLUE_CELL_B_Y_OFFSET = -6;
        assertEquals(86.0, Field.cellY(Alliance.BLUE, HiveCell.A), EPS);
        assertEquals(S - 86.0 - 6, Field.cellY(Alliance.BLUE, HiveCell.B), EPS);
        assertEquals(S - 86.0, Field.cellY(Alliance.RED, HiveCell.A), EPS);
        assertEquals(86.0 + 6, Field.cellY(Alliance.RED, HiveCell.B), EPS);
    }

    @Test
    public void cellsFollowTheMirrorRules() {
        assertEquals(84.2, Field.cellX(Alliance.BLUE, HiveCell.A), EPS);
        assertEquals(86.0, Field.cellY(Alliance.BLUE, HiveCell.A), EPS);
        assertEquals(84.2, Field.cellX(Alliance.BLUE, HiveCell.B), EPS);
        assertEquals(S - 86.0, Field.cellY(Alliance.BLUE, HiveCell.B), EPS);
        assertEquals(S - 84.2, Field.cellX(Alliance.RED, HiveCell.A), EPS);
        assertEquals(S - 86.0, Field.cellY(Alliance.RED, HiveCell.A), EPS);
        assertEquals(S - 84.2, Field.cellX(Alliance.RED, HiveCell.B), EPS);
        assertEquals(86.0, Field.cellY(Alliance.RED, HiveCell.B), EPS);
    }

    @Test
    public void redIsBlueRotated180() {
        Pose red = Field.rotate180(new Pose(10, 20, 0));
        assertEquals(S - 10, red.x(), EPS);
        assertEquals(S - 20, red.y(), EPS);
        assertHeading(Math.PI, red.heading());
        Pose back = Field.rotate180(red);
        assertEquals(10.0, back.x(), EPS);
        assertEquals(20.0, back.y(), EPS);
        assertHeading(0.0, back.heading());
    }

    @Test
    public void startPoseUsesCadEdges() {
        Pose blue = Field.startPose(Alliance.BLUE);
        assertEquals(S - 8.06, blue.x(), EPS);
        assertEquals(S - 6.87, blue.y(), EPS);
        assertHeading(-Math.PI / 2, blue.heading());
        Pose red = Field.startPose(Alliance.RED);
        assertEquals(8.06, red.x(), EPS);
        assertEquals(6.87, red.y(), EPS);
        assertHeading(Math.PI / 2, red.heading());
    }

    @Test
    public void cellOnSidePicksTheCellOnTheRobotsHalf() {
        assertEquals(HiveCell.A, Field.cellOnSide(Alliance.BLUE, 100, HiveCell.B));
        assertEquals(HiveCell.B, Field.cellOnSide(Alliance.BLUE, 40, HiveCell.A));
        assertEquals(HiveCell.B, Field.cellOnSide(Alliance.BLUE, S / 2 + 1, HiveCell.B));
        assertEquals(HiveCell.A, Field.cellOnSide(Alliance.BLUE, S / 2 - 1, HiveCell.A));
        assertEquals(HiveCell.B, Field.cellOnSide(Alliance.RED, 100, HiveCell.A));
        assertEquals(HiveCell.A, Field.cellOnSide(Alliance.RED, 40, HiveCell.B));
    }

    @Test
    public void footprintCornersAtHeadingZero() {
        double[] c = new double[8];
        Field.footprintCorners(72, 72, 0, c);
        assertEquals(81.70, c[0], EPS);
        assertEquals(80.06, c[1], EPS);
        assertEquals(81.70, c[2], EPS);
        assertEquals(63.94, c[3], EPS);
        assertEquals(65.13, c[4], EPS);
        assertEquals(63.94, c[5], EPS);
        assertEquals(65.13, c[6], EPS);
        assertEquals(80.06, c[7], EPS);
    }

    @Test
    public void wallAndFrameChecks() {
        assertTrue(Field.insideWalls(72, 120, -Math.PI / 2, 1.0));
        assertFalse(Field.insideWalls(140, 120, -Math.PI / 2, 1.0));
        assertTrue(Field.clearOfFrame(84.2, 116, -Math.PI / 2, 2.0));
        assertFalse(Field.clearOfFrame(84.2, 100, -Math.PI / 2, 2.0));
    }

    @Test
    public void railClearanceDependsOnWhichWayTheRobotFaces() {
        double[] saved = FieldObstacles.save();
        try {
            FieldObstacles.useDefaults();
            // Right of the blue rail (max x 96.96), 2 in margin: facing it (180) the 9.70 in front reaches x 98.6 at
            // centre 108.3, clear only from 108.67; facing away (0) the 6.87 in back is clear from 105.83.
            assertFalse(Field.clearOfFrame(108.5, 70, Math.PI, 2.0));
            assertTrue(Field.clearOfFrame(108.7, 70, Math.PI, 2.0));
            assertTrue(Field.clearOfFrame(106, 70, 0, 2.0));
            assertFalse(Field.clearOfFrame(105.7, 70, 0, 2.0));
            // Under the hive, between the rails: open floor (facing along the rail, x 74-90).
            assertTrue(Field.clearOfFrame(82, 70, Math.PI / 2, 2.0));
            // Turned 37 degrees there the corners reach x 94.6: on the rail.
            assertFalse(Field.clearOfFrame(82, 70, Math.toRadians(37), 2.0));
            // Past the rail's ends: clear.
            assertTrue(Field.clearOfFrame(95.4, 50.49 - 2 - 9.70 - 0.01, Math.PI / 2, 2.0));
            // Red's rail is blue's turned 180 degrees.
            assertFalse(Field.clearOfFrame(S - 108.5, S - 70, 0, 2.0));
            assertTrue(Field.clearOfFrame(S - 108.7, S - 70, 0, 2.0));
        } finally {
            FieldObstacles.restore(saved);
        }
    }

    @Test
    public void flowersAreObstaclesButNotFrame() {
        double[] saved = FieldObstacles.save();
        try {
            FieldObstacles.useDefaults();
            // The Quality Control flower 1 intake pose: in the flower on purpose (drawn path), not on the hive.
            assertTrue(Field.clearOfFrame(94.9125, 13.57, -Math.PI / 2, 0));
            assertFalse(Field.clearOfObstacles(94.9125, 13.57, -Math.PI / 2));
            // Red flower 1 is blue's turned 180.
            assertFalse(Field.clearOfObstacles(S - 94.9125, S - 13.57, Math.PI / 2));
            // Open floor.
            assertTrue(Field.clearOfObstacles(114.5, 21.8, Math.PI));
        } finally {
            FieldObstacles.restore(saved);
        }
    }

    @Test
    public void theFootprintBoxTestMatchesASampledFootprint() {
        // Against a dense grid of points inside the footprint: overlap iff some footprint point is strictly inside.
        for (int deg = 0; deg < 360; deg += 7) {
            double h = Math.toRadians(deg);
            for (double x = 85; x <= 110; x += 1.7) {
                for (double y = 40; y <= 60; y += 1.9) {
                    boolean exact = Field.footprintOverlapsBox(x, y, Math.cos(h), Math.sin(h), 94, 97, 50, 90);
                    boolean sampled = false;
                    for (double f = -Field.ROBOT_BACK_IN; f <= Field.ROBOT_FRONT_IN && !sampled; f += 0.25) {
                        for (double l = -Field.ROBOT_SIDE_IN; l <= Field.ROBOT_SIDE_IN && !sampled; l += 0.25) {
                            double px = x + f * Math.cos(h) - l * Math.sin(h);
                            double py = y + f * Math.sin(h) + l * Math.cos(h);
                            sampled = px > 94 && px < 97 && py > 50 && py < 90;
                        }
                    }
                    if (exact != sampled) {
                        // Only a graze thinner than the sample step may disagree.
                        assertTrue(String.format(java.util.Locale.US, "(%.1f, %.1f, %d deg): exact %b sampled %b",
                                x, y, deg, exact, sampled), exact && grazes(x, y, h));
                    }
                }
            }
        }
    }

    /** The box, shrunk 0.4 in all round (more than the sample step), misses the footprint: the overlap is a graze. */
    private static boolean grazes(double x, double y, double h) {
        return !Field.footprintOverlapsBox(x, y, Math.cos(h), Math.sin(h), 94.4, 96.6, 50.4, 89.6);
    }
}
