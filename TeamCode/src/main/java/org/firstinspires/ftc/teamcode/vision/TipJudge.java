package org.firstinspires.ftc.teamcode.vision;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.HiveCell;

import java.util.List;

/**
 * Turns camera frames of hive tags into a debounced HiveState. Both cells seen: the higher cluster is up. One cell
 * seen: its tilt sign says whether it is up. A new state counts only after CONFIRM_FRAMES decided frames in a row;
 * no tag of ours for STALE_S seconds reads UNKNOWN until one is seen again.
 */
@Configurable
public final class TipJudge {

    /** One cluster seen: tilt within this of level decides nothing. */
    public static double TILT_DEADBAND_DEG = 5;
    /** Both clusters seen: heights within this of each other decide nothing. */
    public static double HEIGHT_DEADBAND_IN = 1;
    /** Tags below this decision margin are ignored. */
    public static double MIN_DECISION_MARGIN = 20;
    /** No tag of ours for longer than this = UNKNOWN. */
    public static double STALE_S = 0.5;
    /** Decided frames in a row before the state changes; below 1 counts as 1. */
    public static int CONFIRM_FRAMES = 3;
    /** +1: a cell whose tags read positive tilt is up. Set to -1 if the Hive Camera Test shows the opposite. */
    public static double UP_TILT_SIGN = 1;

    private static final int BLUE_A_FIRST_ID = 42;
    private static final int BLUE_B_FIRST_ID = 38;
    private static final int RED_A_FIRST_ID = 34;
    private static final int RED_B_FIRST_ID = 30;
    private static final int TAGS_PER_CELL = 4;

    private final Alliance alliance;
    private HiveState confirmed = HiveState.UNKNOWN;
    private HiveState candidate = HiveState.UNKNOWN;
    private int candidateFrames = 0;
    private double lastSeenS = Double.NaN;

    public TipJudge(Alliance alliance) {
        this.alliance = alliance;
    }

    /** One camera frame (possibly with no tags) at timeS seconds. */
    public void frame(List<TagReading> tags, double timeS) {
        for (TagReading tag : tags) {
            if (accepted(tag, alliance)) {
                lastSeenS = timeS;
                break;
            }
        }
        HiveState now = decide(tags, alliance);
        if (now == HiveState.UNKNOWN) {
            candidate = HiveState.UNKNOWN;
            candidateFrames = 0;
            return;
        }
        if (now == candidate) {
            candidateFrames++;
        } else {
            candidate = now;
            candidateFrames = 1;
        }
        if (candidateFrames >= Math.max(1, CONFIRM_FRAMES)) {
            confirmed = candidate;
        }
    }

    /** The confirmed state at timeS, or UNKNOWN when nothing of ours was seen in the last STALE_S seconds. */
    public HiveState state(double timeS) {
        if (Double.isNaN(lastSeenS) || timeS - lastSeenS > STALE_S) {
            return HiveState.UNKNOWN;
        }
        return confirmed;
    }

    /** The cell a tag id sits on for this alliance; null for any other id. */
    public static HiveCell cellOf(Alliance alliance, int id) {
        int aFirst = alliance == Alliance.BLUE ? BLUE_A_FIRST_ID : RED_A_FIRST_ID;
        int bFirst = alliance == Alliance.BLUE ? BLUE_B_FIRST_ID : RED_B_FIRST_ID;
        if (id >= aFirst && id < aFirst + TAGS_PER_CELL) {
            return HiveCell.A;
        }
        if (id >= bFirst && id < bFirst + TAGS_PER_CELL) {
            return HiveCell.B;
        }
        return null;
    }

    static boolean accepted(TagReading tag, Alliance alliance) {
        return cellOf(alliance, tag.id) != null && tag.decisionMargin >= MIN_DECISION_MARGIN
                && Double.isFinite(tag.tiltDeg) && Double.isFinite(tag.heightIn);
    }

    /** One frame's decision, no debounce. */
    public static HiveState decide(List<TagReading> tags, Alliance alliance) {
        double tiltA = 0, tiltB = 0, heightA = 0, heightB = 0;
        int countA = 0, countB = 0;
        for (TagReading tag : tags) {
            if (!accepted(tag, alliance)) {
                continue;
            }
            if (cellOf(alliance, tag.id) == HiveCell.A) {
                tiltA += tag.tiltDeg;
                heightA += tag.heightIn;
                countA++;
            } else {
                tiltB += tag.tiltDeg;
                heightB += tag.heightIn;
                countB++;
            }
        }
        if (countA > 0 && countB > 0) {
            double aAboveB = heightA / countA - heightB / countB;
            if (aAboveB > HEIGHT_DEADBAND_IN) {
                return HiveState.A_UP;
            }
            if (aAboveB < -HEIGHT_DEADBAND_IN) {
                return HiveState.B_UP;
            }
            return HiveState.UNKNOWN;
        }
        if (countA > 0) {
            return fromTilt(tiltA / countA, HiveCell.A);
        }
        if (countB > 0) {
            return fromTilt(tiltB / countB, HiveCell.B);
        }
        return HiveState.UNKNOWN;
    }

    private static HiveState fromTilt(double tiltDeg, HiveCell cell) {
        double up = tiltDeg * UP_TILT_SIGN;
        if (up > TILT_DEADBAND_DEG) {
            return cell == HiveCell.A ? HiveState.A_UP : HiveState.B_UP;
        }
        if (up < -TILT_DEADBAND_DEG) {
            return cell == HiveCell.A ? HiveState.B_UP : HiveState.A_UP;
        }
        return HiveState.UNKNOWN;
    }
}
