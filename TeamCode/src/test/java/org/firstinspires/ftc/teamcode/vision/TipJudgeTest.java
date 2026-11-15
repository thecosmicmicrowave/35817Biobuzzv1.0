package org.firstinspires.ftc.teamcode.vision;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;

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

    private double[] saved;
    private int savedFrames;

    @Before
    public void setUp() {
        saved = new double[] {TipJudge.TILT_DEADBAND_DEG, TipJudge.HEIGHT_DEADBAND_IN, TipJudge.MIN_DECISION_MARGIN,
                TipJudge.STALE_S, TipJudge.UP_TILT_SIGN};
        savedFrames = TipJudge.CONFIRM_FRAMES;
        TipJudge.TILT_DEADBAND_DEG = 5;
        TipJudge.HEIGHT_DEADBAND_IN = 1;
        TipJudge.MIN_DECISION_MARGIN = 20;
        TipJudge.STALE_S = 0.5;
        TipJudge.UP_TILT_SIGN = 1;
        TipJudge.CONFIRM_FRAMES = 3;
    }

    @After
    public void tearDown() {
        TipJudge.TILT_DEADBAND_DEG = saved[0];
        TipJudge.HEIGHT_DEADBAND_IN = saved[1];
        TipJudge.MIN_DECISION_MARGIN = saved[2];
        TipJudge.STALE_S = saved[3];
        TipJudge.UP_TILT_SIGN = saved[4];
        TipJudge.CONFIRM_FRAMES = savedFrames;
    }

    private static TagReading tag(int id, double tiltDeg, double heightIn) {
        return new TagReading(id, tiltDeg, heightIn, 50);
    }

    /** Blue: A tags 42-45 at height a, B tags 38-41 at height b, level. */
    private static List<TagReading> blueBoth(double a, double b) {
        return Arrays.asList(tag(42, 0, a), tag(43, 0, a), tag(38, 0, b), tag(39, 0, b));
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
    public void bothClustersSeenTheHigherCellIsUp() {
        assertEquals(HiveState.A_UP, TipJudge.decide(blueBoth(20, 10), Alliance.BLUE));
        assertEquals(HiveState.B_UP, TipJudge.decide(blueBoth(10, 20), Alliance.BLUE));
        assertEquals("within the height deadband", HiveState.UNKNOWN,
                TipJudge.decide(blueBoth(10.5, 10), Alliance.BLUE));
    }

    @Test
    public void oneClusterSeenDecidesFromItsTilt() {
        assertEquals(HiveState.A_UP, TipJudge.decide(Collections.singletonList(tag(42, 12, 15)), Alliance.BLUE));
        assertEquals(HiveState.B_UP, TipJudge.decide(Collections.singletonList(tag(42, -12, 15)), Alliance.BLUE));
        assertEquals(HiveState.B_UP, TipJudge.decide(Collections.singletonList(tag(38, 12, 15)), Alliance.BLUE));
        assertEquals("within the tilt deadband", HiveState.UNKNOWN,
                TipJudge.decide(Collections.singletonList(tag(42, 3, 15)), Alliance.BLUE));
        TipJudge.UP_TILT_SIGN = -1;
        assertEquals("sign flipped", HiveState.B_UP,
                TipJudge.decide(Collections.singletonList(tag(42, 12, 15)), Alliance.BLUE));
    }

    @Test
    public void weakTagsAndOtherAllianceTagsAreIgnored() {
        List<TagReading> tags = new ArrayList<>();
        tags.add(new TagReading(42, 12, 15, 5));
        tags.add(tag(34, 12, 15));
        assertEquals(HiveState.UNKNOWN, TipJudge.decide(tags, Alliance.BLUE));
        assertEquals(HiveState.UNKNOWN, TipJudge.decide(Collections.singletonList(tag(42, Double.NaN, 15)),
                Alliance.BLUE));
    }

    @Test
    public void stateChangesOnlyAfterConfirmFramesInARow() {
        TipJudge judge = new TipJudge(Alliance.BLUE);
        assertEquals("nothing seen yet", HiveState.UNKNOWN, judge.state(0));
        judge.frame(blueBoth(20, 10), 0.00);
        judge.frame(blueBoth(20, 10), 0.03);
        assertEquals("2 of 3 frames", HiveState.UNKNOWN, judge.state(0.03));
        judge.frame(blueBoth(20, 10), 0.06);
        assertEquals(HiveState.A_UP, judge.state(0.06));
        judge.frame(blueBoth(10, 20), 0.09);
        judge.frame(blueBoth(10, 20), 0.12);
        assertEquals("tip not confirmed yet", HiveState.A_UP, judge.state(0.12));
        judge.frame(blueBoth(10, 20), 0.15);
        assertEquals(HiveState.B_UP, judge.state(0.15));
    }

    @Test
    public void anUndecidedFrameRestartsTheCount() {
        TipJudge judge = new TipJudge(Alliance.BLUE);
        judge.frame(blueBoth(20, 10), 0.00);
        judge.frame(blueBoth(20, 10), 0.03);
        judge.frame(blueBoth(10.2, 10), 0.06);
        judge.frame(blueBoth(20, 10), 0.09);
        assertEquals(HiveState.UNKNOWN, judge.state(0.09));
    }

    @Test
    public void noTagsForStaleSecondsIsUnknownUntilSeenAgain() {
        TipJudge judge = new TipJudge(Alliance.BLUE);
        for (int i = 0; i < 3; i++) {
            judge.frame(blueBoth(20, 10), i * 0.03);
        }
        assertEquals(HiveState.A_UP, judge.state(0.5));
        judge.frame(Collections.<TagReading>emptyList(), 0.4);
        assertEquals("stale", HiveState.UNKNOWN, judge.state(0.7));
        judge.frame(blueBoth(20, 10), 0.8);
        assertEquals("seen again keeps the confirmed state", HiveState.A_UP, judge.state(0.8));
    }
}
