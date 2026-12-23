package org.firstinspires.ftc.teamcode.vision;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.field.FieldObstacles;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/**
 * Fix 9 (binding user correction): NEVER more than maxBalls, grab-zone takes included (holding 5 is over-possession, a
 * yellow card). Take 4 when possible, otherwise fewer. Ranking = most balls within the room, then the old tie-breaks.
 * Touching balls must count as separate balls (MERGE_IN under a ball diameter), or a cluster is planned as one.
 */
public class BallPickerExtrasTest {

    private double[] saved;
    private int savedMax;
    private double[] savedFrame;
    private double[] savedObstacles;

    @Before
    public void setUp() {
        saved = new double[] {BallPicker.MIN_RADIUS_IN, BallPicker.END_PAST_IN, BallPicker.GRAB_AHEAD_IN,
                BallPicker.INTAKE_WIDTH_IN, BallPicker.EDGE_GRAB_IN, BallPicker.MERGE_IN};
        savedMax = BallPicker.MAX_BALLS;
        BallPicker.MIN_RADIUS_IN = 12;
        BallPicker.END_PAST_IN = 3;
        BallPicker.GRAB_AHEAD_IN = 6;
        BallPicker.INTAKE_WIDTH_IN = 12.75;
        BallPicker.EDGE_GRAB_IN = 0;
        BallPicker.MAX_BALLS = 4;
        savedFrame = new double[] {Field.FRAME_MIN_X, Field.FRAME_MAX_X, Field.FRAME_MIN_Y, Field.FRAME_MAX_Y};
        Field.FRAME_MIN_X = 52.5 - (144 - Field.SIZE_IN) / 2;
        Field.FRAME_MAX_X = 91.5 - (144 - Field.SIZE_IN) / 2;
        Field.FRAME_MIN_Y = 47.3 - (144 - Field.SIZE_IN) / 2;
        Field.FRAME_MAX_Y = 96.7 - (144 - Field.SIZE_IN) / 2;
        savedObstacles = FieldObstacles.openFloor(); // open floor; obstacle tests put the real ones back
    }

    @After
    public void tearDown() {
        BallPicker.MIN_RADIUS_IN = saved[0];
        BallPicker.END_PAST_IN = saved[1];
        BallPicker.GRAB_AHEAD_IN = saved[2];
        BallPicker.INTAKE_WIDTH_IN = saved[3];
        BallPicker.EDGE_GRAB_IN = saved[4];
        BallPicker.MERGE_IN = saved[5];
        BallPicker.MAX_BALLS = savedMax;
        BallPicker.boundPruning = true;
        Field.FRAME_MIN_X = savedFrame[0];
        Field.FRAME_MAX_X = savedFrame[1];
        Field.FRAME_MIN_Y = savedFrame[2];
        Field.FRAME_MAX_Y = savedFrame[3];
        FieldObstacles.restore(savedObstacles);
    }

    private static final Pose START = new Pose(110, 24, Math.PI / 2);
    private static final double D = 2 * BallGeometry.BALL_RADIUS_IN;

    /** Three balls in a sideways line, touching: any pass takes all three or pushes one. */
    static List<FloorBall> sidewaysThree(double x, double y) {
        return new ArrayList<>(Arrays.asList(new FloorBall(x - D, y), new FloorBall(x, y), new FloorBall(x + D, y)));
    }

    /** Two balls side by side, touching. */
    static List<FloorBall> pair(double x, double y) {
        return new ArrayList<>(Arrays.asList(new FloorBall(x - D / 2, y), new FloorBall(x + D / 2, y)));
    }

    private static List<FloorBall> column() {
        return new ArrayList<>(Arrays.asList(new FloorBall(110, 45), new FloorBall(110, 55), new FloorBall(110, 65)));
    }

    /**
     * The plan counts every ball the robot really takes (BallPickerGrabTest.takenBy), never more than maxBalls; prints
     * it and returns the real count.
     */
    private static int assertCountsEveryTake(String name, BallPlan plan, List<FloorBall> seen, int maxBalls) {
        List<FloorBall> taken = BallPickerGrabTest.takenBy(plan, seen);
        StringBuilder s = new StringBuilder();
        for (FloorBall b : taken) {
            s.append(String.format(Locale.US, " (%.1f, %.1f)", b.x, b.y));
        }
        System.out.println(name + ": plan counts " + plan.covered().size() + " in " + plan.stageCount()
                + " stage(s), really takes " + taken.size() + ":" + s);
        assertEquals(name + ": real takes vs the plan's count", plan.covered().size(), taken.size());
        assertTrue(name + ": takes " + taken.size() + " > " + maxBalls, taken.size() <= maxBalls);
        return taken.size();
    }

    private static boolean takesAny(BallPlan plan, List<FloorBall> balls) {
        for (FloorBall c : plan.covered()) {
            for (FloorBall b : balls) {
                if (Math.hypot(c.x - b.x, c.y - b.y) < 1e-6) {
                    return true;
                }
            }
        }
        return false;
    }

    @Test
    public void touchingBallsAreNotMergedIntoOne() {
        // Found in Fix 9: MERGE_IN was 3 in, more than the 2.8 in between two touching balls' centres, so a touching
        // cluster the tracker had split (Fix 8) was merged back into one ball by the planner.
        assertTrue("MERGE_IN " + BallPicker.MERGE_IN + " must be under a ball diameter " + D,
                BallPicker.MERGE_IN < D - 0.5);
        double h = D * Math.sqrt(3) / 2;
        List<FloorBall> triangle = Arrays.asList(new FloorBall(110, 80), new FloorBall(110 - D / 2, 80 + h),
                new FloorBall(110 + D / 2, 80 + h));
        assertEquals(3, BallPicker.merge(triangle).size());
        assertEquals(3, BallPicker.merge(sidewaysThree(110, 80)).size());
        // Still one ball: two reads of one ball an inch apart.
        assertEquals(1, BallPicker.merge(Arrays.asList(new FloorBall(110, 80), new FloorBall(110.6, 80.7))).size());
    }

    @Test
    public void theRankingIsMostBallsNeverMoreThanTheRoom() {
        // compareCounts(a, b, max) > 0: taking a balls ranks above taking b.
        assertTrue("3 beats 5 with room 4", BallPicker.compareCounts(3, 5, 4) > 0);
        assertTrue("4 beats 5", BallPicker.compareCounts(4, 5, 4) > 0);
        assertTrue("4 beats 3", BallPicker.compareCounts(4, 3, 4) > 0);
        assertTrue("room 3: 3 beats 4", BallPicker.compareCounts(3, 4, 3) > 0);
        assertTrue("1 beats 6", BallPicker.compareCounts(1, 6, 4) > 0);
        assertEquals(0, BallPicker.compareCounts(4, 4, 4));
        assertTrue(BallPicker.compareCounts(5, 3, 4) < 0);
    }

    @Test
    public void aFourthBallThatOnlyComesWithAFifthIsLeft() {
        // Three in a column, then a touching pair straight ahead: the 4th ball only comes with the 5th (a pass at one
        // takes both or pushes the other). Never 5: stop at 3 (and leave the pair).
        List<FloorBall> seen = column();
        seen.addAll(pair(110, 82));
        BallPlan plan = BallPicker.plan(START, seen, Alliance.BLUE, 4);
        assertEquals(3, assertCountsEveryTake("column + pair", plan, seen, 4));
        assertFalse(takesAny(plan, pair(110, 82)));
    }

    @Test
    public void fourIsTakenWhenAWayAroundThePairExists() {
        // The same, plus a single ball off to the side: a 4-ball plan without the pair exists, so it is the plan.
        List<FloorBall> seen = column();
        seen.addAll(pair(110, 82));
        seen.add(SIDE);
        BallPlan plan = BallPicker.plan(START, seen, Alliance.BLUE, 4);
        assertEquals(4, assertCountsEveryTake("column + pair + side", plan, seen, 4));
        assertFalse(takesAny(plan, pair(110, 82)));
    }

    /** A single ball the planner can take instead of the pair (see fourIsTakenWhenAWayAroundThePairExists). */
    static final FloorBall SIDE = new FloorBall(122, 74);

    @Test
    public void withRoomForThreeAPairThatWouldMakeFourIsLeft() {
        // Room 3: the two nearest and a lone ball make 3; the two nearest and the pair would make 4.
        List<FloorBall> seen = new ArrayList<>(Arrays.asList(new FloorBall(110, 45), new FloorBall(110, 55)));
        seen.addAll(pair(110, 66));
        seen.add(new FloorBall(122, 60));
        BallPlan plan = BallPicker.plan(START, seen, Alliance.BLUE, 3);
        assertEquals(3, assertCountsEveryTake("room 3", plan, seen, 3));
    }

    @Test
    public void aSidewaysClusterOfThreeThatWouldMakeFiveIsLeft() {
        // Two singles then a sideways cluster of three: 2 + 3 = 5 is never allowed; stop at 2.
        List<FloorBall> seen = new ArrayList<>(Arrays.asList(new FloorBall(110, 45), new FloorBall(110, 55)));
        seen.addAll(sidewaysThree(110, 72));
        BallPlan plan = BallPicker.plan(START, seen, Alliance.BLUE, 4);
        assertEquals(2, assertCountsEveryTake("2 + cluster", plan, seen, 4));
        // With room 5 (a test-only hopper) the whole cluster is taken: it is the room, not the cluster, that stops it.
        BallPicker.MAX_BALLS = 5;
        assertEquals(5, assertCountsEveryTake("2 + cluster, room 5", BallPicker.plan(START, seen, Alliance.BLUE, 5),
                seen, 5));
    }

    @Test
    public void theOldFiveBallRowsTakeFourWithNoExtra() {
        // The Fix 7 rows (four in a row, a fifth 3-5 in past the fourth): 4 without the fifth.
        Pose start = new Pose(110, 30, Math.PI / 2);
        for (double gap : new double[] {3, 4, 5}) {
            List<FloorBall> seen = new ArrayList<>(Arrays.asList(new FloorBall(110, 45), new FloorBall(110, 53),
                    new FloorBall(110, 61), new FloorBall(110, 69), new FloorBall(111, 69 + gap)));
            BallPlan plan = BallPicker.plan(start, seen, Alliance.BLUE, 4);
            assertEquals(4, assertCountsEveryTake("row gap " + gap, plan, seen, 4));
        }
    }

    @Test
    public void pruningGivesTheSamePlanWithClustersInPlay() {
        List<List<FloorBall>> layouts = new ArrayList<>();
        List<FloorBall> a = column();
        a.addAll(pair(110, 82));
        layouts.add(a);
        List<FloorBall> b = new ArrayList<>(a);
        b.add(SIDE);
        layouts.add(b);
        List<FloorBall> c = new ArrayList<>(Arrays.asList(new FloorBall(110, 45), new FloorBall(110, 55)));
        c.addAll(sidewaysThree(110, 72));
        layouts.add(c);
        for (int k = 0; k < layouts.size(); k++) {
            for (int room = 1; room <= 4; room++) {
                BallPicker.boundPruning = true;
                BallPlan pruned = BallPicker.plan(START, layouts.get(k), Alliance.BLUE, room);
                BallPicker.boundPruning = false;
                BallPlan full = BallPicker.plan(START, layouts.get(k), Alliance.BLUE, room);
                BallPicker.boundPruning = true;
                String name = "layout " + k + " room " + room;
                assertEquals(name, full.covered().size(), pruned.covered().size());
                assertEquals(name, full.stageCount(), pruned.stageCount());
                assertEquals(name, full.cost(), pruned.cost(), 1e-6);
            }
        }
    }

    @Test
    public void planningWithClustersIsStillFast() {
        // Many balls, clusters among them, every aim slot used; and never more than the room.
        List<FloorBall> seen = new ArrayList<>();
        seen.addAll(sidewaysThree(104, 50));
        seen.addAll(sidewaysThree(118, 60));
        seen.addAll(pair(108, 72));
        seen.addAll(pair(124, 40));
        seen.add(new FloorBall(112, 44));
        seen.add(new FloorBall(98, 64));
        seen.add(new FloorBall(128, 76));
        BallPicker.plan(START, seen, Alliance.BLUE, 4);
        double worst = 0;
        for (int room = 1; room <= 4; room++) {
            long t0 = System.nanoTime();
            BallPlan plan = BallPicker.plan(START, seen, Alliance.BLUE, room);
            double ms = (System.nanoTime() - t0) / 1e6;
            worst = Math.max(worst, ms);
            assertCountsEveryTake("clusters, room " + room, plan, seen, room);
            System.out.printf(Locale.US, "clusters, room %d: takes %d in %d stage(s), %.1f ms%n", room,
                    plan.covered().size(), plan.stageCount(), ms);
        }
        System.out.printf(Locale.US, "clusters: worst plan %.1f ms (desktop JVM)%n", worst);
        assertTrue("worst plan " + worst + " ms", worst < 500);
    }

    // ---- The rest of a plan from where the robot is now (Replanner's safety check) ----

    @Test
    public void theRestOfAPlanCountsWhatItTakesAndWhatItPushes() {
        List<FloorBall> planned = new ArrayList<>(Arrays.asList(new FloorBall(110, 45), new FloorBall(110, 60)));
        BallPlan plan = BallPicker.plan(START, planned, Alliance.BLUE, 4);
        assertEquals(2, plan.covered().size());
        BallPicker.Rest all = BallPicker.rest(plan, 0, 0, planned, Alliance.BLUE);
        assertEquals(2, all.taken.size());
        assertTrue(all.bumped.isEmpty());

        // A ball 6.5 in to the side of the line between the two: under the side bumper.
        List<FloorBall> withSide = new ArrayList<>(planned);
        withSide.add(new FloorBall(116.5, 52));
        BallPicker.Rest bump = BallPicker.rest(plan, 0, 0, withSide, Alliance.BLUE);
        assertEquals(1, bump.bumped.size());
        assertEquals(116.5, bump.bumped.get(0).x, 1e-9);

        // A third ball in the opening between the two: one more take.
        List<FloorBall> withMid = new ArrayList<>(planned);
        withMid.add(new FloorBall(111, 52));
        assertEquals(3, BallPicker.rest(plan, 0, 0, withMid, Alliance.BLUE).taken.size());

        // From half way along: the first ball is behind; only what is still ahead counts.
        List<Pose> samples = plan.stages().get(0).samples();
        int half = 0;
        while (half < samples.size() && samples.get(half).y() < 50) {
            half++;
        }
        BallPicker.Rest later = BallPicker.rest(plan, 0, half, planned, Alliance.BLUE);
        assertEquals(1, later.taken.size());
        assertEquals(60, later.taken.get(0).y, 1e-9);

        // Past the last stage: nothing.
        assertTrue(BallPicker.rest(plan, 1, 0, withSide, Alliance.BLUE).taken.isEmpty());
        assertFalse(BallPicker.rest(plan, 0, 0, withSide, Alliance.BLUE).bumped.isEmpty());
    }

    @Test
    public void theRestCountsTheGrabZoneAtTheEnd() {
        List<FloorBall> planned = new ArrayList<>(Arrays.asList(new FloorBall(110, 45), new FloorBall(110, 60)));
        BallPlan plan = BallPicker.plan(START, planned, Alliance.BLUE, 4);
        Pose e = plan.end();
        double ahead = Field.ROBOT_FRONT_IN + 3;
        List<FloorBall> seen = new ArrayList<>(planned);
        seen.add(new FloorBall(e.x() + ahead * Math.cos(e.heading()), e.y() + ahead * Math.sin(e.heading())));
        assertEquals(3, BallPicker.rest(plan, 0, 0, seen, Alliance.BLUE).taken.size());
    }
}
