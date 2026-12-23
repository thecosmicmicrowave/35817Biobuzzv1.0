package org.firstinspires.ftc.teamcode.vision;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.HiveCell;

import java.util.ArrayDeque;
import java.util.List;

/**
 * Judges the hive from the cells the turret camera sees, over the counted camera frames of the last VISIBLE_WINDOW_S
 * seconds. The robot looks at the "facing" cell (the one on its side of the hive, Field.cellOnSide, the cell the turret
 * aims at). Each cell seen in at least MIN_SEEN_FRAMES frames votes from its signed elevation (TILT_SIGN x (elevation of
 * the TILT_TAG_AXIS tag axis - TILT_ZERO), mean over the frames that saw it; gravity only, any viewpoint):
 * <ul>
 * <li>above +TILT_DEADBAND_DEG: that cell is up; below -TILT_DEADBAND_DEG: that cell is down (other up);</li>
 * <li>inside the deadband (or no elevation): visibility - a seen cell is up (tags of a down cell usually turn away).</li>
 * </ul>
 * Facing cell seen in no frame, with at least MIN_FRAMES_FOR_GONE frames and the camera streaming: the facing cell is
 * down. Conflicting votes, no vote, a 1-frame flicker, too few frames, camera not streaming, no frame for STALE_S or no
 * facing cell: no decision. Only frames taken while the turret is on its target count, and a new facing cell starts
 * the window over.
 * <p>
 * Latch: state() is the last decision (UNKNOWN until the first), so a moment of UNKNOWN does not forget the hive;
 * current() is what the window says right now, fresh() whether that is decisive, and decisionCount()/lastDecisionS()
 * tell waits (TipCommands) a new decision from a remembered one.
 */
@Configurable
public final class TipJudge {

    public static final int TAG_UP = 0;
    public static final int TAG_RIGHT = 1;
    public static final int TAG_NORMAL = 2;

    /** Sliding window of counted camera frames, seconds. */
    public static double VISIBLE_WINDOW_S = 0.6;
    /** Frames in the window that must see a cell before it votes (1 = a single frame is enough). */
    public static int MIN_SEEN_FRAMES = 2;
    /** Frames the window must hold, none seeing the facing cell, before it counts as gone (down). */
    public static int MIN_FRAMES_FOR_GONE = 5;
    /** Tags below this decision margin are ignored. */
    public static double MIN_DECISION_MARGIN = 20;
    /** No camera frame processed for longer than this = no current decision (the latch stays). */
    public static double STALE_S = 0.5;
    /** Which tag axis's elevation votes: 0 = tag up (robot data: cell A up reads +30.9), 1 = tag right, 2 = normal. */
    public static int TILT_TAG_AXIS = TAG_UP;
    /** +1/-1 so cell A's signed elevation is positive when A is up. Robot data: A up reads +30.9, so +1. */
    public static double TILT_SIGN_A = 1;
    /**
     * +1/-1 so cell B's signed elevation is positive when B is up. NOT CHECKED: cell B has never been seen on the robot.
     * Check in the Hive Camera Test (B up must read positive) and flip if needed.
     */
    public static double TILT_SIGN_B = 1;
    /** Set true once TILT_SIGN_B is confirmed on the robot; until then the Hive Camera Test shows a warning. */
    public static boolean TILT_SIGN_B_CHECKED = false;
    /** Cell A's elevation that counts as level, degrees. */
    public static double TILT_ZERO_A_DEG = 0;
    /** Cell B's elevation that counts as level, degrees. */
    public static double TILT_ZERO_B_DEG = 0;
    /** Signed elevation within this of zero: no tilt vote, visibility decides, degrees. */
    public static double TILT_DEADBAND_DEG = 8;

    private static final int BLUE_A_FIRST_ID = 42;
    private static final int BLUE_B_FIRST_ID = 38;
    private static final int RED_A_FIRST_ID = 34;
    private static final int RED_B_FIRST_ID = 30;
    private static final int TAGS_PER_CELL = 4;

    private final Alliance alliance;
    /** Window frames: time, A seen (1/0), B seen (1/0), A signed elevation (NaN), B signed elevation (NaN). */
    private final ArrayDeque<double[]> window = new ArrayDeque<>();
    private HiveCell facing;
    private double lastFrameS = Double.NaN;
    private boolean lastStreaming = false;
    private HiveState latched = HiveState.UNKNOWN;
    private double lastDecisionS = Double.NaN;
    private long decisions = 0;

    public TipJudge(Alliance alliance) {
        this.alliance = alliance;
    }

    /**
     * One processed camera frame (possibly with no tags) at timeS seconds. facing = the cell on the robot's side
     * (null = unknown); aimed = the turret was on its target, so the frame counts; streaming = the camera reports
     * STREAMING. A counted frame whose window decides updates the latch.
     */
    public void frame(List<TagReading> tags, HiveCell facing, boolean aimed, boolean streaming, double timeS) {
        lastFrameS = timeS;
        lastStreaming = streaming;
        if (facing != this.facing) {
            window.clear();
            this.facing = facing;
        }
        if (facing == null || !aimed) {
            return;
        }
        boolean seenA = false;
        boolean seenB = false;
        double sumA = 0;
        double sumB = 0;
        int nA = 0;
        int nB = 0;
        for (TagReading tag : tags) {
            HiveCell cell = cellOf(alliance, tag.id);
            if (cell == null || !(tag.decisionMargin >= MIN_DECISION_MARGIN)) {
                continue;
            }
            double signed = signedElevation(tag, cell);
            if (cell == HiveCell.A) {
                seenA = true;
                if (Double.isFinite(signed)) {
                    sumA += signed;
                    nA++;
                }
            } else {
                seenB = true;
                if (Double.isFinite(signed)) {
                    sumB += signed;
                    nB++;
                }
            }
        }
        window.addLast(new double[] {timeS, seenA ? 1 : 0, seenB ? 1 : 0, nA > 0 ? sumA / nA : Double.NaN,
                nB > 0 ? sumB / nB : Double.NaN});
        trim(timeS);
        HiveState now = evaluate(timeS, null);
        if (now != HiveState.UNKNOWN) {
            latched = now;
            lastDecisionS = timeS;
            decisions++;
        }
    }

    /** A reading's signed elevation for its cell: TILT_SIGN x (elevation of the TILT_TAG_AXIS axis - TILT_ZERO). */
    public static double signedElevation(TagReading tag, HiveCell cell) {
        double elevation = TILT_TAG_AXIS == TAG_RIGHT ? tag.elevRightDeg
                : TILT_TAG_AXIS == TAG_NORMAL ? tag.elevNormalDeg : tag.elevUpDeg;
        return cell == HiveCell.A ? TILT_SIGN_A * (elevation - TILT_ZERO_A_DEG)
                : TILT_SIGN_B * (elevation - TILT_ZERO_B_DEG);
    }

    private void trim(double timeS) {
        while (!window.isEmpty() && timeS - window.peekFirst()[0] > VISIBLE_WINDOW_S) {
            window.removeFirst();
        }
    }

    private int count(double timeS, int index) {
        trim(timeS);
        int n = 0;
        for (double[] frame : window) {
            n += index < 0 || frame[index] > 0 ? 1 : 0;
        }
        return n;
    }

    /** Counting frames in the window at timeS. */
    public int framesInWindow(double timeS) {
        return count(timeS, -1);
    }

    /** Window frames that saw this cell. */
    public int seenInWindow(HiveCell cell, double timeS) {
        return count(timeS, cell == HiveCell.A ? 1 : 2);
    }

    /** Window frames that saw the facing cell (0 without a facing cell). */
    public int facingSeenInWindow(double timeS) {
        return facing == null ? 0 : seenInWindow(facing, timeS);
    }

    /** Window frames that saw the other cell (0 without a facing cell). */
    public int otherSeenInWindow(double timeS) {
        return facing == null ? 0 : seenInWindow(facing.other(), timeS);
    }

    /** Mean signed elevation of a cell over the window frames that saw it, degrees; NaN if none. */
    public double signedElevation(HiveCell cell, double timeS) {
        trim(timeS);
        int index = cell == HiveCell.A ? 3 : 4;
        double sum = 0;
        int n = 0;
        for (double[] frame : window) {
            if (Double.isFinite(frame[index])) {
                sum += frame[index];
                n++;
            }
        }
        return n == 0 ? Double.NaN : sum / n;
    }

    /** What one seen cell's window says: this cell up, the other cell up, or null (not seen enough). */
    public HiveCell vote(HiveCell cell, double timeS) {
        if (seenInWindow(cell, timeS) < Math.max(1, MIN_SEEN_FRAMES)) {
            return null;
        }
        double signed = signedElevation(cell, timeS);
        if (signed < -TILT_DEADBAND_DEG) {
            return cell.other();
        }
        return cell; // tilted up, or level / unknown: visible = up
    }

    /** The facing cell of the newest frame (null when unknown). */
    public HiveCell facing() {
        return facing;
    }

    /** The latched judgement: the last decision (UNKNOWN until the first). */
    public HiveState state(double timeS) {
        return latched;
    }

    /** What the window says at timeS (UNKNOWN when undecided or stale). */
    public HiveState current(double timeS) {
        return evaluate(timeS, null);
    }

    /** True when the window decides right now (state() is not just remembered). */
    public boolean fresh(double timeS) {
        return current(timeS) != HiveState.UNKNOWN;
    }

    /** Time of the last decisive counted frame, seconds (NaN before the first). */
    public double lastDecisionS() {
        return lastDecisionS;
    }

    /** Decisive counted frames so far (grows with every new decision). */
    public long decisionCount() {
        return decisions;
    }

    /** Why the window says what it says, for telemetry. */
    public String reason(double timeS) {
        StringBuilder why = new StringBuilder();
        evaluate(timeS, why);
        return why.toString();
    }

    /** The window's decision at timeS; explains itself into why when not null. */
    private HiveState evaluate(double timeS, StringBuilder why) {
        if (facing == null) {
            return explain(why, "no facing cell", HiveState.UNKNOWN);
        }
        if (Double.isNaN(lastFrameS) || timeS - lastFrameS > STALE_S) {
            return explain(why, "no camera frame for " + STALE_S + " s", HiveState.UNKNOWN);
        }
        int frames = framesInWindow(timeS);
        int minSeen = Math.max(1, MIN_SEEN_FRAMES);
        int minGone = Math.max(1, MIN_FRAMES_FOR_GONE);
        HiveCell up = null;
        boolean conflict = false;
        StringBuilder notes = new StringBuilder();
        for (HiveCell cell : HiveCell.values()) {
            int seen = seenInWindow(cell, timeS);
            HiveCell vote = vote(cell, timeS);
            if (vote != null) {
                notes.append(String.format(java.util.Locale.US, "%s seen %d, elev %.1f -> %s up; ", cell, seen,
                        signedElevation(cell, timeS), vote));
            } else if (seen > 0) {
                notes.append(cell).append(" seen only ").append(seen).append(" (flicker); ");
            }
            if (vote != null) {
                conflict |= up != null && up != vote;
                up = vote;
            }
        }
        if (seenInWindow(facing, timeS) == 0) {
            if (frames < minGone) {
                notes.append("facing ").append(facing).append(" not seen, only ").append(frames)
                        .append(" aimed frames (need ").append(minGone).append("); ");
            } else if (!lastStreaming) {
                notes.append("facing ").append(facing).append(" not seen but camera not streaming; ");
            } else {
                notes.append("facing ").append(facing).append(" gone in ").append(frames).append(" frames -> ")
                        .append(facing.other()).append(" up; ");
                conflict |= up != null && up != facing.other();
                up = facing.other();
            }
        }
        if (conflict) {
            return explain(why, notes + "conflicting votes", HiveState.UNKNOWN);
        }
        if (up == null) {
            return explain(why, notes + "no vote", HiveState.UNKNOWN);
        }
        return explain(why, notes.toString(), up == HiveCell.A ? HiveState.A_UP : HiveState.B_UP);
    }

    private static HiveState explain(StringBuilder why, String text, HiveState state) {
        if (why != null) {
            why.append(text);
        }
        return state;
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

    /** The first tag id of a cell's cluster for this alliance (HiveCamera reports a cluster as this id). */
    public static int firstId(Alliance alliance, HiveCell cell) {
        if (alliance == Alliance.BLUE) {
            return cell == HiveCell.A ? BLUE_A_FIRST_ID : BLUE_B_FIRST_ID;
        }
        return cell == HiveCell.A ? RED_A_FIRST_ID : RED_B_FIRST_ID;
    }

}
