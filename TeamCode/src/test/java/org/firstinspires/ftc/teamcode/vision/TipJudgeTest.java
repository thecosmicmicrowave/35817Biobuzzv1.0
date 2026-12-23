package org.firstinspires.ftc.teamcode.vision;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.HiveCell;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

public class TipJudgeTest {

    /** Camera frame spacing in these tests, seconds (about 33 fps). */
    private static final double DT = 0.03;

    private double[] saved;
    private int[] savedFrames;

    @Before
    public void setUp() {
        saved = new double[] {TipJudge.VISIBLE_WINDOW_S, TipJudge.MIN_DECISION_MARGIN, TipJudge.STALE_S,
                TipJudge.TILT_SIGN_A, TipJudge.TILT_SIGN_B, TipJudge.TILT_ZERO_A_DEG, TipJudge.TILT_ZERO_B_DEG,
                TipJudge.TILT_DEADBAND_DEG};
        savedFrames = new int[] {TipJudge.MIN_SEEN_FRAMES, TipJudge.MIN_FRAMES_FOR_GONE, TipJudge.TILT_TAG_AXIS};
        TipJudge.VISIBLE_WINDOW_S = 0.6;
        TipJudge.MIN_SEEN_FRAMES = 2;
        TipJudge.MIN_FRAMES_FOR_GONE = 5;
        TipJudge.MIN_DECISION_MARGIN = 20;
        TipJudge.STALE_S = 0.5;
        TipJudge.TILT_TAG_AXIS = TipJudge.TAG_UP;
        TipJudge.TILT_SIGN_A = 1;
        TipJudge.TILT_SIGN_B = 1;
        TipJudge.TILT_ZERO_A_DEG = 0;
        TipJudge.TILT_ZERO_B_DEG = 0;
        TipJudge.TILT_DEADBAND_DEG = 8;
    }

    @After
    public void tearDown() {
        TipJudge.VISIBLE_WINDOW_S = saved[0];
        TipJudge.MIN_DECISION_MARGIN = saved[1];
        TipJudge.STALE_S = saved[2];
        TipJudge.TILT_SIGN_A = saved[3];
        TipJudge.TILT_SIGN_B = saved[4];
        TipJudge.TILT_ZERO_A_DEG = saved[5];
        TipJudge.TILT_ZERO_B_DEG = saved[6];
        TipJudge.TILT_DEADBAND_DEG = saved[7];
        TipJudge.MIN_SEEN_FRAMES = savedFrames[0];
        TipJudge.MIN_FRAMES_FOR_GONE = savedFrames[1];
        TipJudge.TILT_TAG_AXIS = savedFrames[2];
    }

    /** A seen cell whose tag axes all sit 30 deg above horizontal (cell A up on the robot: tag up +30.9). */
    private static TagReading tag(int id) {
        return tilted(id, 30);
    }

    /** A seen cell with every tag axis at this elevation, degrees. */
    private static TagReading tilted(int id, double elevDeg) {
        return TagReading.world(id, 40, elevDeg, 50);
    }

    private static List<TagReading> seen(int id) {
        return Collections.singletonList(tag(id));
    }

    private static final List<TagReading> NONE = Collections.emptyList();

    /** n frames from time t0, every DT, all with these tags, aimed, streaming; returns the time of the last frame. */
    private static double frames(TipJudge judge, int n, double t0, List<TagReading> tags, HiveCell facing) {
        return frames(judge, n, t0, tags, facing, true, true);
    }

    private static double frames(TipJudge judge, int n, double t0, List<TagReading> tags, HiveCell facing,
            boolean aimed, boolean streaming) {
        double t = t0;
        for (int i = 0; i < n; i++) {
            t = t0 + i * DT;
            judge.frame(tags, facing, aimed, streaming, t);
        }
        return t;
    }

    @Test
    public void tagIdsMapToCellsPerAlliance() {
        assertEquals(HiveCell.A, TipJudge.cellOf(Alliance.BLUE, 42));
        assertEquals(HiveCell.A, TipJudge.cellOf(Alliance.BLUE, 45));
        assertEquals(HiveCell.B, TipJudge.cellOf(Alliance.BLUE, 38));
        assertEquals(HiveCell.B, TipJudge.cellOf(Alliance.BLUE, 41));
        assertEquals(HiveCell.A, TipJudge.cellOf(Alliance.RED, 34));
        assertEquals(HiveCell.A, TipJudge.cellOf(Alliance.RED, 37));
        assertEquals(HiveCell.B, TipJudge.cellOf(Alliance.RED, 30));
        assertEquals(HiveCell.B, TipJudge.cellOf(Alliance.RED, 33));
        assertNull("red tag on blue", TipJudge.cellOf(Alliance.BLUE, 34));
        assertNull("blue tag on red", TipJudge.cellOf(Alliance.RED, 42));
        assertNull(TipJudge.cellOf(Alliance.BLUE, 46));
    }

    @Test
    public void facingCellSeenMeansItIsUp() {
        TipJudge judge = new TipJudge(Alliance.BLUE);
        double t = frames(judge, 5, 0, seen(42), HiveCell.A);
        assertEquals(HiveState.A_UP, judge.current(t));
        TipJudge other = new TipJudge(Alliance.BLUE);
        t = frames(other, 5, 0, seen(38), HiveCell.B);
        assertEquals(HiveState.B_UP, other.current(t));
    }

    @Test
    public void facingCellGoneWithAHealthyCameraMeansItIsDown() {
        TipJudge facingB = new TipJudge(Alliance.BLUE);
        double t = frames(facingB, 5, 0, NONE, HiveCell.B);
        assertEquals("B gone = B down = A up", HiveState.A_UP, facingB.current(t));
        TipJudge facingA = new TipJudge(Alliance.BLUE);
        t = frames(facingA, 5, 0, NONE, HiveCell.A);
        assertEquals(HiveState.B_UP, facingA.current(t));
    }

    @Test
    public void goneNeedsEnoughFramesAndAStreamingCamera() {
        TipJudge judge = new TipJudge(Alliance.BLUE);
        assertEquals("nothing yet", HiveState.UNKNOWN, judge.current(0));
        assertEquals("nothing latched yet", HiveState.UNKNOWN, judge.state(0));
        double t = frames(judge, 4, 0, NONE, HiveCell.B);
        assertEquals("4 frames is too few", HiveState.UNKNOWN, judge.current(t));
        t = frames(judge, 6, t + DT, NONE, HiveCell.B);
        assertEquals(HiveState.A_UP, judge.current(t));
        TipJudge notStreaming = new TipJudge(Alliance.BLUE);
        t = frames(notStreaming, 10, 0, NONE, HiveCell.B, true, false);
        assertEquals("camera not streaming", HiveState.UNKNOWN, notStreaming.current(t));
    }

    @Test
    public void noFramesForStaleSecondsIsUnknownNow() {
        TipJudge judge = new TipJudge(Alliance.BLUE);
        double t = frames(judge, 10, 0, seen(38), HiveCell.B);
        assertEquals(HiveState.B_UP, judge.current(t + 0.4));
        assertEquals("no frame for 0.6 s", HiveState.UNKNOWN, judge.current(t + 0.6));
        assertEquals("but the latch remembers", HiveState.B_UP, judge.state(t + 0.6));
        assertFalse(judge.fresh(t + 0.6));
    }

    @Test
    public void oldSightingsLeaveTheWindow() {
        TipJudge judge = new TipJudge(Alliance.BLUE);
        double t = frames(judge, 5, 0, seen(38), HiveCell.B);
        t = frames(judge, 10, t + DT, NONE, HiveCell.B);
        assertEquals("sightings still in the 0.6 s window", HiveState.B_UP, judge.current(t));
        t = frames(judge, 20, t + DT, NONE, HiveCell.B);
        assertEquals("B tipped away: A up", HiveState.A_UP, judge.current(t));
    }

    @Test
    public void aSingleFlickerIsNeitherSeenNorGone() {
        // Seen in 1 of 10 frames: below MIN_SEEN_FRAMES (2) but not 0 -> UNKNOWN (the safe answer at the check).
        TipJudge judge = new TipJudge(Alliance.BLUE);
        double t = frames(judge, 5, 0, NONE, HiveCell.B);
        t = frames(judge, 1, t + DT, seen(38), HiveCell.B);
        t = frames(judge, 4, t + DT, NONE, HiveCell.B);
        assertEquals(1, judge.facingSeenInWindow(t));
        assertEquals(10, judge.framesInWindow(t));
        assertEquals(HiveState.UNKNOWN, judge.current(t));
        t = frames(judge, 1, t + DT, seen(38), HiveCell.B);
        assertEquals("seen twice = up", HiveState.B_UP, judge.current(t));
    }

    @Test
    public void redAllianceUsesRedIds() {
        TipJudge seenA = new TipJudge(Alliance.RED);
        double t = frames(seenA, 5, 0, seen(34), HiveCell.A);
        assertEquals(HiveState.A_UP, seenA.current(t));
        TipJudge blueTagsOnRed = new TipJudge(Alliance.RED);
        t = frames(blueTagsOnRed, 5, 0, seen(42), HiveCell.A);
        assertEquals("blue tags are not ours: A gone", HiveState.B_UP, blueTagsOnRed.current(t));
    }

    @Test
    public void theOtherCellSeenCountsAsItsUp() {
        TipJudge judge = new TipJudge(Alliance.BLUE);
        double t = frames(judge, 2, 0, seen(42), HiveCell.B);
        assertEquals("A seen from the B side: A up, even with few frames", HiveState.A_UP, judge.current(t));
        TipJudge both = new TipJudge(Alliance.BLUE);
        t = frames(both, 5, 0, Arrays.asList(tag(42), tag(38)), HiveCell.B);
        assertEquals("both visible contradicts the rule", HiveState.UNKNOWN, both.current(t));
    }

    @Test
    public void weakTagsAreNotSeen() {
        TipJudge judge = new TipJudge(Alliance.BLUE);
        List<TagReading> weak = new ArrayList<>();
        weak.add(TagReading.world(38, 40, 30, 5));
        double t = frames(judge, 5, 0, weak, HiveCell.B);
        assertEquals(0, judge.facingSeenInWindow(t));
        assertEquals(HiveState.A_UP, judge.current(t));
    }

    @Test
    public void framesWhileTheTurretIsNotOnTheCellDoNotCount() {
        TipJudge judge = new TipJudge(Alliance.BLUE);
        double t = frames(judge, 10, 0, NONE, HiveCell.B, false, true);
        assertEquals(0, judge.framesInWindow(t));
        assertEquals("turret swinging: not gone", HiveState.UNKNOWN, judge.current(t));
    }

    @Test
    public void aNewFacingCellStartsTheWindowOver() {
        TipJudge judge = new TipJudge(Alliance.BLUE);
        double t = frames(judge, 5, 0, seen(42), HiveCell.A);
        assertEquals(HiveState.A_UP, judge.current(t));
        t = frames(judge, 2, t + DT, NONE, HiveCell.B);
        assertEquals("2 frames facing B", 2, judge.framesInWindow(t));
        assertEquals(HiveState.UNKNOWN, judge.current(t));
        assertEquals(HiveCell.B, judge.facing());
    }

    @Test
    public void noFacingCellIsUnknown() {
        TipJudge judge = new TipJudge(Alliance.BLUE);
        double t = frames(judge, 10, 0, NONE, null);
        assertEquals(HiveState.UNKNOWN, judge.current(t));
    }

    @Test
    public void theReasonSaysWhy() {
        TipJudge judge = new TipJudge(Alliance.BLUE);
        double t = frames(judge, 5, 0, NONE, HiveCell.B);
        assertTrue(judge.reason(t), judge.reason(t).contains("gone"));
        TipJudge notStreaming = new TipJudge(Alliance.BLUE);
        t = frames(notStreaming, 5, 0, NONE, HiveCell.B, true, false);
        assertTrue(notStreaming.reason(t), notStreaming.reason(t).contains("not streaming"));
    }

    // ---------------------------------------------------------------- hybrid: elevation of seen cells

    @Test
    public void aSeenCellTiltedDownMeansTheOtherIsUp() {
        // From some spots a DOWN cell A is still visible: its tag-up axis then points below horizontal.
        TipJudge judge = new TipJudge(Alliance.BLUE);
        double t = frames(judge, 5, 0, Collections.singletonList(tilted(42, -30)), HiveCell.A);
        assertEquals(HiveState.B_UP, judge.current(t));
        assertEquals(-30, judge.signedElevation(HiveCell.A, t), 1e-9);
    }

    @Test
    public void withinTheDeadbandVisibilityDecides() {
        TipJudge judge = new TipJudge(Alliance.BLUE);
        double t = frames(judge, 5, 0, Collections.singletonList(tilted(42, 5)), HiveCell.A);
        assertEquals("5 deg is inside 8: seen facing cell = up", HiveState.A_UP, judge.current(t));
        TipJudge other = new TipJudge(Alliance.BLUE);
        t = frames(other, 5, 0, Collections.singletonList(tilted(42, -5)), HiveCell.B);
        assertEquals("other cell seen, level: its up", HiveState.A_UP, other.current(t));
    }

    @Test
    public void signsZerosAndAxisApply() {
        TipJudge.TILT_SIGN_A = -1;
        TipJudge judge = new TipJudge(Alliance.BLUE);
        double t = frames(judge, 5, 0, seen(42), HiveCell.A);
        assertEquals("A sign flipped: +30 reads down", HiveState.B_UP, judge.current(t));
        TipJudge.TILT_SIGN_A = 1;
        TipJudge.TILT_ZERO_A_DEG = 40;
        TipJudge zeroed = new TipJudge(Alliance.BLUE);
        t = frames(zeroed, 5, 0, seen(42), HiveCell.A);
        assertEquals("30 - 40 = -10: down", HiveState.B_UP, zeroed.current(t));
        TipJudge.TILT_ZERO_A_DEG = 0;
        TipJudge.TILT_TAG_AXIS = TipJudge.TAG_RIGHT;
        TipJudge axis = new TipJudge(Alliance.BLUE);
        t = frames(axis, 5, 0, Collections.singletonList(TagReading.world(42, 40, 30, -30, 0, 50)), HiveCell.A);
        assertEquals("right axis -30: down", HiveState.B_UP, axis.current(t));
    }

    @Test
    public void conflictingVotesAreUnknownAndAgreeingVotesDecide() {
        TipJudge conflict = new TipJudge(Alliance.BLUE);
        double t = frames(conflict, 5, 0, Arrays.asList(tilted(42, 30), tilted(38, 30)), HiveCell.A);
        assertEquals("A up and B up", HiveState.UNKNOWN, conflict.current(t));
        TipJudge agree = new TipJudge(Alliance.BLUE);
        t = frames(agree, 5, 0, Arrays.asList(tilted(42, 30), tilted(38, -30)), HiveCell.A);
        assertEquals("A up and B down", HiveState.A_UP, agree.current(t));
    }

    // ---------------------------------------------------------------- latch

    @Test
    public void theLatchHoldsThroughUndecidedWindows() {
        TipJudge judge = new TipJudge(Alliance.BLUE);
        double t = frames(judge, 5, 0, seen(42), HiveCell.A);
        double decided = t;
        assertEquals(HiveState.A_UP, judge.state(t));
        assertTrue(judge.fresh(t));
        long count = judge.decisionCount();
        t = frames(judge, 30, t + DT, NONE, HiveCell.A, false, true); // turret swinging: no decision
        assertEquals(HiveState.UNKNOWN, judge.current(t));
        assertEquals("latched", HiveState.A_UP, judge.state(t));
        assertFalse(judge.fresh(t));
        assertEquals(decided, judge.lastDecisionS(), 1e-9);
        assertEquals("no new decision", count, judge.decisionCount());
        t = frames(judge, 10, t + DT, NONE, HiveCell.A);
        assertEquals("A gone: B up, latched anew", HiveState.B_UP, judge.state(t));
        assertTrue(judge.decisionCount() > count);
    }
}
