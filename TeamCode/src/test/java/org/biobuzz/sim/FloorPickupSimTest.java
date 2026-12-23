package org.biobuzz.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.autos.StepMarks;
import org.firstinspires.ftc.teamcode.commands.FloorCommands;
import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.field.FieldObstacles;
import org.firstinspires.ftc.teamcode.sim.FloorPickupSim;
import org.firstinspires.ftc.teamcode.vision.BallPicker;
import org.horizon36596.simloop.opmode.OpModePhase;
import org.horizon36596.simloop.opmode.OpModeRunResult;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.function.BiConsumer;

/**
 * FloorCommands.pickUp(robot, 4) on the sim robot, blue half (see FloorPickupSim). Each run must plan one curve over
 * the expected number of balls; the TRUE robot pose must pass within PASS_IN of each ball centre (in order) without
 * stopping between them, and the routine must end inside the auto period within END_IN of the curve's run-past end.
 * On every tick the centre stays on blue's half (x >= 70.75) and the footprint inside the walls (0.5 in tolerance) and
 * off the hive frame.
 */
public class FloorPickupSimTest {

    private static final double AUTO_S = 30.0;
    private static final double WALL_TOLERANCE_IN = 0.5;
    private static final double MIN_X = 70.75;
    private static final double END_IN = 6;
    private static final double PASS_IN = 2.5;
    /** Allowed error of the true end against "front bumper END_PAST_IN past the farthest ball". */
    private static final double END_PAST_TOL_IN = 1.5;
    /** Slowest allowed true speed between the first and last ball (a stop would be near 0). */
    private static final double MIN_SPEED_IN_S = 5;
    /** Moved this far from the start = the drive has begun. */
    private static final double MOVED_IN = 2;
    /** Heading error allowed when the drive begins after a start turn. */
    private static final double TURN_DONE_DEG = 10;

    private double[] savedFrame;
    private double[] savedObstacles;

    @Before
    public void setUp() {
        savedFrame = new double[] {Field.FRAME_MIN_X, Field.FRAME_MAX_X, Field.FRAME_MIN_Y, Field.FRAME_MAX_Y};
        Field.FRAME_MIN_X = 52.5 - (144 - Field.SIZE_IN) / 2;
        Field.FRAME_MAX_X = 91.5 - (144 - Field.SIZE_IN) / 2;
        Field.FRAME_MIN_Y = 47.3 - (144 - Field.SIZE_IN) / 2;
        Field.FRAME_MAX_Y = 96.7 - (144 - Field.SIZE_IN) / 2;
        savedObstacles = FieldObstacles.openFloor(); // open floor; obstacle tests put the real ones back
    }

    @After
    public void tearDown() {
        Field.FRAME_MIN_X = savedFrame[0];
        Field.FRAME_MAX_X = savedFrame[1];
        Field.FRAME_MIN_Y = savedFrame[2];
        Field.FRAME_MAX_Y = savedFrame[3];
        FieldObstacles.restore(savedObstacles);
        // A practice-mode sim leaves it on: never into the next test.
        BallPicker.practice = false;
    }

    /** One run's step sink, per-tick watcher and the plan it reported. */
    private static final class Watch implements BiConsumer<String, String> {
        final BiobuzzSim sim = new BiobuzzSim();
        double activeStart = Double.NaN;
        double endTime = Double.NaN;
        boolean ended;
        double minX = Double.MAX_VALUE;
        int ticksPastWall;
        int ticksOnFrame;
        String firstBad = null;
        /** x, y, heading, time. */
        final List<double[]> samples = new ArrayList<>();
        double[][] route;
        double[] planEnd;
        double[][] points;
        double[][] covered;
        int[] scan;
        String[] watchLines;
        int[] stages;
        double[][] lastCovered;
        String safety;
        String[] stageLines;

        @Override
        public synchronized void accept(String id, String event) {
            if (StepMarks.ROUTINE_END.equals(id)) {
                ended = true;
                endTime = sim.timer.time() - activeStart;
            }
        }

        synchronized void onTick(OpModePhase phase, int tickInPhase) {
            if (phase == OpModePhase.ACTIVE && tickInPhase == 0) {
                activeStart = sim.timer.time();
            }
        }

        synchronized void afterStep() {
            double px = sim.pedroX();
            double py = sim.pedroY();
            double ph = sim.heading();
            minX = Math.min(minX, px);
            samples.add(new double[] {px, py, ph, sim.timer.time()});
            if (!Field.insideWalls(px, py, ph, -WALL_TOLERANCE_IN)) {
                ticksPastWall++;
                if (firstBad == null) {
                    firstBad = String.format(Locale.US, "past a wall at (%.2f, %.2f, %.1f deg)", px, py,
                            Math.toDegrees(ph));
                }
            }
            if (!Field.clearOfFrame(px, py, ph, 0)) {
                ticksOnFrame++;
                if (firstBad == null) {
                    firstBad = String.format(Locale.US, "on the frame at (%.2f, %.2f, %.1f deg)", px, py,
                            Math.toDegrees(ph));
                }
            }
        }

        /** Speed (in/s) around sample i, from its neighbours. */
        double speedAt(int i) {
            int a = Math.max(0, i - 1);
            int b = Math.min(samples.size() - 1, i + 1);
            double dt = samples.get(b)[3] - samples.get(a)[3];
            if (dt <= 0) {
                return 0;
            }
            return Math.hypot(samples.get(b)[0] - samples.get(a)[0], samples.get(b)[1] - samples.get(a)[1]) / dt;
        }
    }

    private static Watch run(Class<? extends FloorPickupSim> sim, double[] start) {
        final Watch watch = new Watch();
        watch.sim.placeAt(start[0], start[1], start[2]);
        Object savedSteps = AutoSimTest.swapIn(StepMarks.SINK_KEY, watch);
        Object savedRoute = AutoSimTest.swapIn(FloorPickupSim.ROUTE_KEY, null);
        Object savedEnd = AutoSimTest.swapIn(FloorPickupSim.END_KEY, null);
        Object savedPoints = AutoSimTest.swapIn(FloorPickupSim.POINTS_KEY, null);
        Object savedCovered = AutoSimTest.swapIn(FloorPickupSim.COVERED_KEY, null);
        Object savedScan = AutoSimTest.swapIn(FloorPickupSim.SCAN_KEY, null);
        Object savedStages = AutoSimTest.swapIn(FloorPickupSim.STAGES_KEY, null);
        Object savedLast = AutoSimTest.swapIn(FloorPickupSim.LAST_COVERED_KEY, null);
        Object savedWatch = AutoSimTest.swapIn(FloorPickupSim.WATCH_KEY, null);
        Object savedSafety = AutoSimTest.swapIn(FloorPickupSim.SAFETY_KEY, null);
        Object savedLines = AutoSimTest.swapIn(FloorPickupSim.STAGE_LINES_KEY, null);
        OpModeRunResult result;
        try {
            result = watch.sim.runner(sim, dt -> watch.afterStep())
                    .gamepads((phase, tickInPhase, gamepad1, gamepad2) -> watch.onTick(phase, tickInPhase))
                    .run();
            watch.route = (double[][]) OpMode.blackboard.get(FloorPickupSim.ROUTE_KEY);
            watch.planEnd = (double[]) OpMode.blackboard.get(FloorPickupSim.END_KEY);
            watch.points = (double[][]) OpMode.blackboard.get(FloorPickupSim.POINTS_KEY);
            watch.covered = (double[][]) OpMode.blackboard.get(FloorPickupSim.COVERED_KEY);
            watch.scan = (int[]) OpMode.blackboard.get(FloorPickupSim.SCAN_KEY);
            watch.stages = (int[]) OpMode.blackboard.get(FloorPickupSim.STAGES_KEY);
            watch.lastCovered = (double[][]) OpMode.blackboard.get(FloorPickupSim.LAST_COVERED_KEY);
            watch.watchLines = (String[]) OpMode.blackboard.get(FloorPickupSim.WATCH_KEY);
            watch.safety = (String) OpMode.blackboard.get(FloorPickupSim.SAFETY_KEY);
            watch.stageLines = (String[]) OpMode.blackboard.get(FloorPickupSim.STAGE_LINES_KEY);
        } finally {
            AutoSimTest.putBack(FloorPickupSim.SAFETY_KEY, savedSafety);
            AutoSimTest.putBack(FloorPickupSim.STAGE_LINES_KEY, savedLines);
            AutoSimTest.putBack(StepMarks.SINK_KEY, savedSteps);
            AutoSimTest.putBack(FloorPickupSim.ROUTE_KEY, savedRoute);
            AutoSimTest.putBack(FloorPickupSim.END_KEY, savedEnd);
            AutoSimTest.putBack(FloorPickupSim.POINTS_KEY, savedPoints);
            AutoSimTest.putBack(FloorPickupSim.COVERED_KEY, savedCovered);
            AutoSimTest.putBack(FloorPickupSim.SCAN_KEY, savedScan);
            AutoSimTest.putBack(FloorPickupSim.STAGES_KEY, savedStages);
            AutoSimTest.putBack(FloorPickupSim.LAST_COVERED_KEY, savedLast);
            AutoSimTest.putBack(FloorPickupSim.WATCH_KEY, savedWatch);
        }
        StringBuilder where = new StringBuilder();
        if (watch.route != null) {
            for (double[] t : watch.route) {
                where.append(String.format(Locale.US, " (%.1f, %.1f, %.0f deg)", t[0], t[1], Math.toDegrees(t[2])));
            }
        }
        System.out.printf(Locale.US, "%s: routine-end %s s of %.0f, end pose (%.2f, %.2f, %.1f deg),"
                        + " balls%s, curve end %s, min x %.2f, warnings %s%n", sim.getSimpleName(),
                watch.ended ? String.format(Locale.US, "%.2f", watch.endTime) : "never", AUTO_S,
                watch.sim.pedroX(), watch.sim.pedroY(), Math.toDegrees(watch.sim.heading()), where,
                watch.planEnd == null ? "none"
                        : String.format(Locale.US, "(%.2f, %.2f)", watch.planEnd[0], watch.planEnd[1]),
                watch.minX, result.warnings());
        System.out.printf(Locale.US, "%s: scan looks %s, balls seen %s, drive began %.2f s after start%n",
                sim.getSimpleName(), watch.scan == null ? "?" : String.valueOf(watch.scan[0]),
                watch.scan == null ? "?" : String.valueOf(watch.scan[1]), driveBegan(watch, start));
        System.out.printf(Locale.US, "%s: re-plans %s, peak turn rate before the drive %.0f deg/s, camera: %s%n",
                sim.getSimpleName(), watch.scan == null || watch.scan.length < 3 ? "?" : String.valueOf(watch.scan[2]),
                peakTurnBeforeDrive(watch, start),
                watch.watchLines == null ? "?" : String.join(" | ", watch.watchLines));
        return watch;
    }

    /** |turn rate| (deg/s) around sample i, from its neighbours. */
    private static double turnRateAt(Watch watch, int i) {
        int a = Math.max(0, i - 1);
        int b = Math.min(watch.samples.size() - 1, i + 1);
        double dt = watch.samples.get(b)[3] - watch.samples.get(a)[3];
        return dt <= 0 ? 0 : angleDeg(watch.samples.get(b)[2], watch.samples.get(a)[2]) / dt;
    }

    private static int driveBeganIndex(Watch watch, double[] start) {
        for (int i = 0; i < watch.samples.size(); i++) {
            double[] s = watch.samples.get(i);
            if (Math.hypot(s[0] - start[0], s[1] - start[1]) > MOVED_IN) {
                return i;
            }
        }
        return watch.samples.size();
    }

    private static double peakTurnBeforeDrive(Watch watch, double[] start) {
        double peak = 0;
        int end = driveBeganIndex(watch, start);
        for (int i = 0; i < end; i++) {
            peak = Math.max(peak, turnRateAt(watch, i));
        }
        return peak;
    }

    /**
     * The longest stretch (s) the robot stood still (turning under 5 deg/s) between first turning more than 5 deg off
     * the start heading and its last sample before the drive (or the sweep's end back at the start heading).
     */
    private static double longestStillDuringSweep(Watch watch, double[] start) {
        int end = driveBeganIndex(watch, start);
        int from = -1;
        int to = -1;
        for (int i = 0; i < end; i++) {
            if (angleDeg(watch.samples.get(i)[2], start[2]) > 5) {
                if (from < 0) {
                    from = i;
                }
                to = i;
            }
        }
        double longest = 0;
        double stillSince = Double.NaN;
        for (int i = Math.max(0, from); i <= to && from >= 0; i++) {
            double t = watch.samples.get(i)[3];
            if (turnRateAt(watch, i) < 5) {
                if (Double.isNaN(stillSince)) {
                    stillSince = t;
                }
                longest = Math.max(longest, t - stillSince);
            } else {
                stillSince = Double.NaN;
            }
        }
        return longest;
    }

    /** Seconds from the active start to the first tick MOVED_IN from the start position (looks and turns before). */
    private static double driveBegan(Watch watch, double[] start) {
        for (double[] s : watch.samples) {
            if (Math.hypot(s[0] - start[0], s[1] - start[1]) > MOVED_IN) {
                return s[3] - watch.activeStart;
            }
        }
        return Double.NaN;
    }

    /**
     * The checks every pickup run must pass. balls = every ball on the field in this run; covered = how many the plan
     * must sweep. On the TRUE track each planned ball must pass through the intake (BallPicker.coverage), and no ball
     * may enter the footprint before it is in the intake.
     */
    private static void assertDroveTheCurve(String name, Watch watch, double[][] balls, int covered) {
        double x = watch.sim.pedroX();
        double y = watch.sim.pedroY();
        assertTrue(name + ": routine-end never came; end pose (" + x + ", " + y + ")", watch.ended);
        assertTrue(name + ": routine-end at " + watch.endTime + " s, not before " + AUTO_S, watch.endTime < AUTO_S);
        assertNotNull(name + ": pickUp reported no plan", watch.route);
        assertNotNull(name + ": pickUp reported no covered balls", watch.covered);
        assertEquals(name + ": balls the plan sweeps", covered, watch.covered.length);
        assertTrue(name + ": no aims", watch.route.length > 0);
        // True track: each planned ball goes through the intake; nothing is bumped first.
        boolean[] taken = new boolean[balls.length];
        int[] takenAt = new int[balls.length];
        double[] margin = new double[balls.length];
        String bump = null;
        for (int k = 0; k < watch.samples.size(); k++) {
            double[] s = watch.samples.get(k);
            double tx = Math.cos(s[2]);
            double ty = Math.sin(s[2]);
            for (int i = 0; i < balls.length; i++) {
                if (taken[i]) {
                    continue;
                }
                int c = BallPicker.coverage(s[0], s[1], tx, ty, balls[i][0], balls[i][1]);
                if (c == BallPicker.HIT && bump == null) {
                    bump = String.format(Locale.US, "ball (%.1f, %.1f) bumped at (%.2f, %.2f, %.1f deg)", balls[i][0],
                            balls[i][1], s[0], s[1], Math.toDegrees(s[2]));
                }
                if (c == BallPicker.COVERED) {
                    taken[i] = true;
                    takenAt[i] = k;
                    double lateral = Math.abs(-(balls[i][0] - s[0]) * ty + (balls[i][1] - s[1]) * tx);
                    margin[i] = BallPicker.openingHalfWidth() - lateral;
                }
            }
        }
        // Fix 7: where the robot holds with the intake on (still, after the drive began: stage ends and the end of the
        // run) the rollers pull in what is in the grab zone too. The robot has no ball sensors: count it.
        boolean[] grabbedAt = new boolean[balls.length];
        double[] start = watch.samples.get(0);
        int began = driveBeganIndex(watch, start);
        for (int k = began; k < watch.samples.size(); k++) {
            if (k != watch.samples.size() - 1 && watch.speedAt(k) >= 1) {
                continue;
            }
            double[] s = watch.samples.get(k);
            for (int i = 0; i < balls.length; i++) {
                if (!taken[i] && BallPicker.inGrabZone(s[0], s[1], Math.cos(s[2]), Math.sin(s[2]), balls[i][0],
                        balls[i][1])) {
                    taken[i] = true;
                    grabbedAt[i] = true;
                    takenAt[i] = k;
                }
            }
        }
        int takenCount = 0;
        StringBuilder grabs = new StringBuilder();
        for (int i = 0; i < balls.length; i++) {
            takenCount += taken[i] ? 1 : 0;
            if (grabbedAt[i]) {
                grabs.append(String.format(Locale.US, " (%.1f, %.1f)", balls[i][0], balls[i][1]));
            }
        }
        StringBuilder sweeps = new StringBuilder();
        for (double[] b : watch.covered) {
            int i = indexOf(balls, b);
            assertTrue(name + ": planned ball not on the field", i >= 0);
            sweeps.append(taken[i] ? String.format(Locale.US, " (%.1f, %.1f) taken, %.2f in inside the opening, seen"
                    + " %.2f in off;", balls[i][0], balls[i][1], margin[i], Math.hypot(b[0] - balls[i][0],
                    b[1] - balls[i][1])) : String.format(Locale.US, " (%.1f, %.1f) MISSED;", b[0], b[1]));
        }
        System.out.println(name + ": true-track intake:" + sweeps + (bump == null ? " no bumps" : " " + bump)
                + "; grab zone at a hold:" + (grabs.length() == 0 ? " none" : grabs.toString()) + "; takes "
                + takenCount);
        assertEquals(name + ": balls the true track takes (grab zone included) vs the plan's count",
                watch.covered.length, takenCount);
        for (double[] b : watch.covered) {
            assertTrue(String.format(Locale.US, "%s: ball (%.1f, %.1f) never went through the intake", name, b[0],
                    b[1]), taken[indexOf(balls, b)]);
        }
        assertTrue(name + ": " + bump, bump == null);
        assertNotNull(name + ": pickUp reported no curve end", watch.planEnd);
        double off = Math.hypot(x - watch.planEnd[0], y - watch.planEnd[1]);
        assertTrue(String.format(Locale.US, "%s: ends %.2f in from the curve end (%.2f, %.2f), at (%.2f, %.2f)", name,
                off, watch.planEnd[0], watch.planEnd[1], x, y), off <= END_IN);
        assertTrue(name + ": robot centre crossed to red: min x " + watch.minX, watch.minX >= MIN_X);
        // The true robot centre passes over each ball in order: the closest approach after the previous ball's.
        StringBuilder passes = new StringBuilder();
        int from = 0;
        int firstPass = -1;
        // Every aim but each stage's last: a stage ends short of its last aim once its balls are in.
        boolean[] stageLast = new boolean[watch.route.length];
        int at = 0;
        for (int n : watch.stages) {
            at += n;
            stageLast[at - 1] = true;
        }
        for (int a = 0; a < watch.route.length; a++) {
            if (stageLast[a]) {
                continue;
            }
            double[] ball = watch.route[a];
            int best = -1;
            double bestDist = Double.MAX_VALUE;
            for (int i = from; i < watch.samples.size(); i++) {
                double[] s = watch.samples.get(i);
                double d = Math.hypot(s[0] - ball[0], s[1] - ball[1]);
                if (d < bestDist) {
                    bestDist = d;
                    best = i;
                }
            }
            passes.append(String.format(Locale.US, " (%.1f, %.1f): %.2f in at %.1f in/s;", ball[0], ball[1],
                    bestDist, watch.speedAt(best)));
            assertTrue(String.format(Locale.US, "%s: closest approach to ball (%.1f, %.1f) is %.2f in", name,
                    ball[0], ball[1], bestDist), bestDist <= PASS_IN);
            from = best;
            if (firstPass < 0) {
                firstPass = best;
            }
        }
        if (firstPass < 0) {
            // One aim: the no-stop span is just the takes (below).
            firstPass = Integer.MAX_VALUE;
        }
        System.out.println(name + ": closest approach to each ball:" + passes);
        // No stops: from the first take or aim to the last, the true speed never drops near zero.
        // With stages the robot stops and turns between them on purpose: then only the last stage's takes count.
        boolean staged = watch.stages.length > 1;
        int spanFrom = staged ? Integer.MAX_VALUE : firstPass;
        int spanTo = staged ? -1 : from;
        for (double[] b : staged ? watch.lastCovered : watch.covered) {
            int i = indexOf(balls, b);
            if (grabbedAt[i]) {
                // Taken at the end hold by the grab zone: the robot is stopped there on purpose.
                continue;
            }
            spanFrom = Math.min(spanFrom, takenAt[i]);
            spanTo = Math.max(spanTo, takenAt[i]);
        }
        double minSpeed = Double.MAX_VALUE;
        double maxSpeed = 0;
        int minAt = spanFrom;
        for (int i = spanFrom; i <= spanTo; i++) {
            double v = watch.speedAt(i);
            if (v < minSpeed) {
                minSpeed = v;
                minAt = i;
            }
            maxSpeed = Math.max(maxSpeed, v);
        }
        double[] slow = watch.samples.get(minAt);
        System.out.printf(Locale.US, "%s: speed from the first take to the last: min %.1f in/s at (%.1f, %.1f),"
                + " max %.1f in/s%n", name, minSpeed, slow[0], slow[1], maxSpeed);
        assertTrue(String.format(Locale.US, "%s: slowed to %.1f in/s at (%.1f, %.1f) between balls", name,
                minSpeed, slow[0], slow[1]), minSpeed >= MIN_SPEED_IN_S);
        // The run ends with the front bumper END_PAST_IN past the farthest ball taken (not RUN_PAST + 9.7 in).
        double ex = watch.sim.pedroX();
        double ey = watch.sim.pedroY();
        double eh = watch.sim.heading();
        double farthest = -Double.MAX_VALUE;
        for (double[] b : watch.lastCovered) {
            int i = indexOf(balls, b);
            if (i >= 0 && grabbedAt[i]) {
                // In front of the bumper on purpose (taken by the grab zone at the stop).
                continue;
            }
            farthest = Math.max(farthest, (b[0] - ex) * Math.cos(eh) + (b[1] - ey) * Math.sin(eh));
        }
        double past = Field.ROBOT_FRONT_IN - farthest;
        System.out.printf(Locale.US, "%s: front bumper %.2f in past the farthest ball taken at the end%n", name, past);
        assertEquals(name + ": front bumper past the farthest ball", BallPicker.END_PAST_IN, past, END_PAST_TOL_IN);
        assertEquals(name + ": ticks past a wall (" + watch.firstBad + ")", 0, watch.ticksPastWall);
        assertEquals(name + ": ticks on the hive frame (" + watch.firstBad + ")", 0, watch.ticksOnFrame);
    }

    /**
     * The field ball a planned ball is (nearest within SEEN_TOL_IN): the plan holds where the camera placed each ball,
     * fused from frames taken while the robot moved, not the exact field position.
     */
    private static int indexOf(double[][] balls, double[] b) {
        int best = -1;
        double bestD = SEEN_TOL_IN;
        for (int i = 0; i < balls.length; i++) {
            double d = Math.hypot(balls[i][0] - b[0], balls[i][1] - b[1]);
            if (d <= bestD) {
                bestD = d;
                best = i;
            }
        }
        return best;
    }

    /** How far a seen ball may be from its true spot, inches (the capture-time placement must be this good). */
    private static final double SEEN_TOL_IN = 1.0;

    private static double angleDeg(double a, double b) {
        return Math.abs(Math.toDegrees(Math.atan2(Math.sin(a - b), Math.cos(a - b))));
    }

    @Test
    public void pickUpDrivesOneCurveOverThreeBlueHalfBalls() {
        Watch watch = run(FloorPickupSim.class, FloorPickupSim.START);
        assertDroveTheCurve("FloorPickupSim", watch, FloorPickupSim.BALLS, 3);
        // No start turn here: the curve leaves along the robot's heading (as odometry has it, a hair off START).
        assertTrue(angleDeg(watch.points[0][2], FloorPickupSim.START[2]) < 5);
    }

    @Test
    public void pickUpTurnsInPlaceFirstWhenTheFirstBallIsFarOffTheHeading() {
        double[] start = FloorPickupSim.TurnFirst.START;
        Watch watch = run(FloorPickupSim.TurnFirst.class, start);
        assertNotNull("pickUp reported no curve", watch.points);
        assertTrue("pickUp planned no curve", watch.points.length > 0);
        double driveHeading = watch.points[0][2];
        double planned = angleDeg(driveHeading, start[2]);
        assertTrue("the plan has no start turn: drive heading " + planned + " deg off the start heading",
                planned > 45);
        // The turn happens in place: when the robot has first moved MOVED_IN from the start it already faces along
        // the curve's start tangent.
        int moved = -1;
        for (int i = 0; i < watch.samples.size() && moved < 0; i++) {
            double[] s = watch.samples.get(i);
            if (Math.hypot(s[0] - start[0], s[1] - start[1]) > MOVED_IN) {
                moved = i;
            }
        }
        assertTrue("never moved", moved >= 0);
        double err = angleDeg(watch.samples.get(moved)[2], driveHeading);
        System.out.printf(Locale.US, "TurnFirst: planned start turn %.1f deg; heading error when the drive began %.1f"
                + " deg%n", planned, err);
        assertTrue(String.format(Locale.US, "heading %.1f deg off the start tangent when the drive began", err),
                err < TURN_DONE_DEG);
        assertDroveTheCurve("TurnFirst", watch, FloorPickupSim.TurnFirst.BALLS, 2);
    }

    @Test
    public void pickUpScansSidewaysForBallsTheStartHeadingCannotSee() {
        Watch watch = run(FloorPickupSim.Scan.class, FloorPickupSim.Scan.START);
        assertNotNull("pickUp reported no scan", watch.scan);
        // Centre look (2 balls), left look (2 more = 4 = maxBalls): the right look is skipped.
        assertEquals("looks", 2, watch.scan[0]);
        assertEquals("balls seen after merging the looks", 4, watch.scan[1]);
        assertNotNull("pickUp reported no covered balls", watch.covered);
        System.out.println("Scan: the plan takes " + watch.covered.length + " of the 4");
        assertEquals("balls the plan takes", 4, watch.covered.length);
        assertDroveTheCurve("Scan", watch, FloorPickupSim.Scan.BALLS, watch.covered.length);
    }

    /** The old flow stood still this long after each scan turn (settle + SETTLE_MS 150 ms + a look). */
    private static final double MAX_STILL_IN_SWEEP_S = 0.1;

    @Test
    public void withCameraLatencyTheSweepSeesTheSideBallsWithoutStopping() {
        Watch watch = run(FloorPickupSim.ScanCamera.class, FloorPickupSim.Scan.START);
        assertNotNull("pickUp reported no scan", watch.scan);
        // The left balls come into view near the end of the left leg; with the camera's latency and two frames needed,
        // they may be confirmed only once the right leg has begun (3 looks), where the sweep then stops early.
        assertTrue("looks " + watch.scan[0], watch.scan[0] >= 2 && watch.scan[0] <= 3);
        assertEquals("balls seen", 4, watch.scan[1]);
        double still = longestStillDuringSweep(watch, FloorPickupSim.Scan.START);
        System.out.printf(Locale.US, "ScanCamera: longest stop during the sweep %.2f s%n", still);
        assertTrue("stood still " + still + " s mid-sweep", still <= MAX_STILL_IN_SWEEP_S);
        assertDroveTheCurve("ScanCamera", watch, FloorPickupSim.Scan.BALLS, 4);
    }

    @Test
    public void withCameraLatencyTheFullSweepFindsTheBallsWithoutStopping() {
        Watch watch = run(FloorPickupSim.MainCamera.class, FloorPickupSim.START);
        double still = longestStillDuringSweep(watch, FloorPickupSim.START);
        System.out.printf(Locale.US, "MainCamera: longest stop during the sweep %.2f s%n", still);
        assertTrue("stood still " + still + " s mid-sweep", still <= MAX_STILL_IN_SWEEP_S);
        assertDroveTheCurve("MainCamera", watch, FloorPickupSim.BALLS, 3);
    }

    @Test
    public void placingFramesWithThePoseWhenReadWouldPutSweptBallsOff() {
        // Control for the capture-time rule: the same camera, but frames placed with the pose at the read (the old
        // rule). Some balls are then seen far from where they are, so the sim above is not passing by accident.
        Watch watch = run(FloorPickupSim.ScanCameraOldRule.class, FloorPickupSim.Scan.START);
        assertNotNull(watch.covered);
        double worst = 0;
        for (double[] b : watch.covered) {
            double nearest = Double.MAX_VALUE;
            for (double[] t : FloorPickupSim.Scan.BALLS) {
                nearest = Math.min(nearest, Math.hypot(t[0] - b[0], t[1] - b[1]));
            }
            worst = Math.max(worst, nearest);
        }
        System.out.printf(Locale.US, "ScanCameraOldRule: worst planned ball %.2f in from any real ball%n", worst);
        assertTrue("old rule only " + worst + " in off", worst > 2 * SEEN_TOL_IN);
    }

    @Test
    public void withTheCameraModelTheColumnAndTheStagesStillPass() {
        assertDroveTheCurve("ColumnCamera", run(FloorPickupSim.ColumnCamera.class, FloorPickupSim.Column.START),
                FloorPickupSim.Column.BALLS, 4);
        Watch stages = run(FloorPickupSim.StagesCamera.class, FloorPickupSim.Stages.START);
        assertDroveTheCurve("StagesCamera", stages, FloorPickupSim.Stages.BALLS, 4);
    }

    @Test
    public void aFifthBallJustPastTheFourthIsNotTakenWithRoomForFour() {
        Watch watch = run(FloorPickupSim.RowOfFive.class, FloorPickupSim.RowOfFive.START);
        assertNotNull(watch.covered);
        assertTrue("plans " + watch.covered.length, watch.covered.length <= 4);
        // assertDroveTheCurve also checks that the true track takes exactly the planned balls, grab zone included.
        assertDroveTheCurve("RowOfFive", watch, FloorPickupSim.RowOfFive.BALLS, watch.covered.length);
    }

    @Test
    public void aBallSeenOnlyWhileDrivingIsAddedByARePlan() {
        Watch watch = run(FloorPickupSim.Reveal.class, FloorPickupSim.Reveal.START);
        assertNotNull("pickUp reported no scan", watch.scan);
        assertTrue("re-plans " + watch.scan[2], watch.scan[2] >= 1);
        assertTrue("re-plans " + watch.scan[2], watch.scan[2] <= 2);
        assertDroveTheCurve("Reveal", watch, FloorPickupSim.Reveal.BALLS, 4);
    }

    @Test
    public void pickUpTakesFourBallsInTwoStagesWhenOneCurveCannot() {
        Watch watch = run(FloorPickupSim.Stages.class, FloorPickupSim.Stages.START);
        System.out.println("Stages: " + watch.stages.length + " stage(s), takes " + watch.covered.length);
        assertEquals("stages", 2, watch.stages.length);
        assertDroveTheCurve("Stages", watch, FloorPickupSim.Stages.BALLS, 4);
    }

    @Test
    public void lookingOverSeveralLoopsGivesTheSamePickup() {
        Watch quick = run(FloorPickupSim.Stages.class, FloorPickupSim.Stages.START);
        Watch slow = run(FloorPickupSim.SlowLookStages.class, FloorPickupSim.Stages.START);
        assertEquals("looks", quick.scan[0], slow.scan[0]);
        assertEquals("balls seen", quick.scan[1], slow.scan[1]);
        assertEquals("stages", quick.stages.length, slow.stages.length);
        assertEquals("aims", quick.route.length, slow.route.length);
        assertEquals("balls taken", quick.covered.length, slow.covered.length);
        for (int i = 0; i < quick.covered.length; i++) {
            assertEquals(quick.covered[i][0], slow.covered[i][0], 1e-9);
            assertEquals(quick.covered[i][1], slow.covered[i][1], 1e-9);
        }
        assertDroveTheCurve("SlowLookStages", slow, FloorPickupSim.Stages.BALLS, 4);
    }

    @Test
    public void pickUpTakesFourBallsInTwoStagesInPracticeMode() {
        Watch watch = run(FloorPickupSim.PracticeStages.class, FloorPickupSim.Stages.START);
        System.out.println("PracticeStages: " + watch.stages.length + " stage(s), takes " + watch.covered.length);
        assertEquals("balls taken", 4, watch.covered.length);
        assertDroveTheCurve("PracticeStages", watch, FloorPickupSim.Stages.BALLS, 4);
    }

    /**
     * Fix 10, the robot case (practice tiles): the left pair, a back-up, then the right pair. The true track takes
     * exactly 4 through the intake (grab zone at a hold counted), pushes none.
     */
    @Test
    public void tightPairsTakeFourWithABackUpBetweenStagesInPracticeMode() {
        Class<?>[] sims = {FloorPickupSim.PracticeTight.class, FloorPickupSim.PracticeTight40.class};
        double[][] starts = {FloorPickupSim.PracticeTight.START, FloorPickupSim.PracticeTight40.START};
        for (int k = 0; k < sims.length; k++) {
            @SuppressWarnings("unchecked")
            Class<? extends FloorPickupSim> sim = (Class<? extends FloorPickupSim>) sims[k];
            String name = sim.getSimpleName();
            Watch watch = run(sim, starts[k]);
            System.out.println(name + ": " + watch.stages.length + " stage(s), takes " + watch.covered.length
                    + ", safety " + watch.safety);
            assertEquals(name + ": balls taken", 4, watch.covered.length);
            assertEquals(name + ": stages", 2, watch.stages.length);
            assertDroveTheCurve(name, watch, FloorPickupSim.PracticeTight.BALLS, 4);
            TrueTrack track = new TrueTrack(watch, FloorPickupSim.PracticeTight.BALLS);
            assertEquals(name + ": true track takes", 4, track.count);
            assertTrue(name + ": " + track.bump, track.bump == null);
            // The plan driven last (no re-plan here): stage 2 starts with the back-up.
            String lines = java.util.Arrays.toString(watch.stageLines);
            System.out.println(name + ": stages " + lines);
            assertEquals(name + ": re-plans", 0, watch.scan[2] + watch.scan[3]);
            assertEquals(name + ": " + lines, 2, watch.stageLines.length);
            assertTrue(name + ": " + lines, watch.stageLines[1].startsWith("2: back "));
        }
    }

    @Test
    public void pickUpSweepsAColumnAheadInOneNearStraightPass() {
        Watch watch = run(FloorPickupSim.Column.class, FloorPickupSim.Column.START);
        assertDroveTheCurve("Column", watch, FloorPickupSim.Column.BALLS, 4);
        double turned = 0;
        for (int i = 1; i < watch.points.length; i++) {
            turned += angleDeg(watch.points[i][2], watch.points[i - 1][2]);
        }
        System.out.printf(Locale.US, "Column: %d aim(s), planned turning %.1f deg%n", watch.route.length, turned);
        assertTrue("aims " + watch.route.length + ", turning " + turned, watch.route.length == 1 || turned < 10);
    }

    /**
     * What the TRUE track takes of these field balls (the same rules as assertDroveTheCurve: the opening at every
     * tick; the grab zone where the robot holds after the drive began) and the first ball it pushes, or null.
     */
    private static final class TrueTrack {
        final boolean[] taken;
        int count;
        String bump;

        TrueTrack(Watch watch, double[][] balls) {
            taken = new boolean[balls.length];
            for (double[] s : watch.samples) {
                double tx = Math.cos(s[2]);
                double ty = Math.sin(s[2]);
                for (int i = 0; i < balls.length; i++) {
                    if (taken[i]) {
                        continue;
                    }
                    int c = BallPicker.coverage(s[0], s[1], tx, ty, balls[i][0], balls[i][1]);
                    if (c == BallPicker.HIT && bump == null) {
                        bump = String.format(Locale.US, "ball (%.1f, %.1f) bumped at (%.2f, %.2f, %.1f deg)",
                                balls[i][0], balls[i][1], s[0], s[1], Math.toDegrees(s[2]));
                    }
                    taken[i] = c == BallPicker.COVERED;
                }
            }
            int began = driveBeganIndex(watch, watch.samples.get(0));
            for (int k = began; k < watch.samples.size(); k++) {
                if (k != watch.samples.size() - 1 && watch.speedAt(k) >= 1) {
                    continue;
                }
                double[] s = watch.samples.get(k);
                for (int i = 0; i < balls.length; i++) {
                    if (!taken[i] && BallPicker.inGrabZone(s[0], s[1], Math.cos(s[2]), Math.sin(s[2]), balls[i][0],
                            balls[i][1])) {
                        taken[i] = true;
                    }
                }
            }
            for (boolean t : taken) {
                count += t ? 1 : 0;
            }
        }
    }

    private static double[][] concat(double[][] a, double[][] b) {
        double[][] out = new double[a.length + b.length][];
        System.arraycopy(a, 0, out, 0, a.length);
        System.arraycopy(b, 0, out, a.length, b.length);
        return out;
    }

    /** Prints and checks one cluster run: true takes, cluster balls taken, bumps, re-plans; returns the true track. */
    private static TrueTrack clusterRun(String name, Watch watch, double[][] balls, double[][] cluster) {
        double[][] all = concat(balls, cluster);
        TrueTrack t = new TrueTrack(watch, all);
        int fromCluster = 0;
        for (int i = balls.length; i < all.length; i++) {
            fromCluster += t.taken[i] ? 1 : 0;
        }
        System.out.printf(Locale.US, "%s: true track takes %d, %d of the cluster; plan counts %d; re-plans %d,"
                        + " safety re-plans %d (%s); %s; end (%.1f, %.1f)%n",
                name, t.count, fromCluster, watch.covered == null ? -1 : watch.covered.length, watch.scan[2],
                watch.scan[3], watch.safety == null || watch.safety.isEmpty() ? "-" : watch.safety,
                t.bump == null ? "no bumps" : t.bump, watch.sim.pedroX(), watch.sim.pedroY());
        assertTrue(name + ": true track takes " + t.count + " > 4 (over-possession)", t.count <= 4);
        // Frames captured faster than BallTracker.MAX_LOOK_SPEED_IN_S are dropped as blurred: where the camera goes
        // blind on the drive, and where it sees again.
        StringBuilder blind = new StringBuilder();
        boolean fast = false;
        for (int k = 0; k < watch.samples.size(); k++) {
            boolean now = watch.speedAt(k) > org.firstinspires.ftc.teamcode.vision.BallTracker.MAX_LOOK_SPEED_IN_S;
            if (now != fast) {
                double[] s = watch.samples.get(k);
                blind.append(String.format(Locale.US, " %s at (%.1f, %.1f)", now ? "blind" : "sees", s[0], s[1]));
                fast = now;
            }
        }
        System.out.println(name + ": camera speed gate:" + (blind.length() == 0 ? " never blind" : blind));
        assertTrue(name + ": routine-end never came", watch.ended);
        assertTrue(name + ": " + t.bump, t.bump == null);
        assertEquals(name + ": ticks past a wall (" + watch.firstBad + ")", 0, watch.ticksPastWall);
        assertEquals(name + ": ticks on the hive frame (" + watch.firstBad + ")", 0, watch.ticksOnFrame);
        assertTrue(name + ": crossed to red", watch.minX >= MIN_X);
        return t;
    }

    @Test
    public void aClusterSeenAsOneBallFarAwayIsAvoidedOnceItSplits() {
        Watch watch = run(FloorPickupSim.Cluster.class, FloorPickupSim.Cluster.START);
        TrueTrack t = clusterRun("Cluster", watch, FloorPickupSim.Cluster.BALLS, FloorPickupSim.Cluster.CLUSTER);
        assertEquals("Cluster: true-track takes", 4, t.count);
        for (int i = 0; i < FloorPickupSim.Cluster.CLUSTER.length; i++) {
            assertTrue("Cluster: took a cluster ball", !t.taken[FloorPickupSim.Cluster.BALLS.length + i]);
        }
        assertTrue("Cluster: safety re-plans " + watch.scan[3], watch.scan[3] >= 1);
        assertEquals("extras", watch.safety);
    }

    @Test
    public void aClusterSeenAsOneBallWithNoWayAroundStopsShort() {
        Watch watch = run(FloorPickupSim.ClusterNoSide.class, FloorPickupSim.Cluster.START);
        TrueTrack t = clusterRun("ClusterNoSide", watch, FloorPickupSim.ClusterNoSide.BALLS,
                FloorPickupSim.Cluster.CLUSTER);
        // No 4-ball plan exists once the cluster splits (taking it at all takes it whole): stop short, cluster left.
        for (int i = 0; i < FloorPickupSim.Cluster.CLUSTER.length; i++) {
            assertTrue("ClusterNoSide: took a cluster ball", !t.taken[FloorPickupSim.ClusterNoSide.BALLS.length + i]);
        }
        assertTrue("ClusterNoSide: safety re-plans " + watch.scan[3] + " (" + watch.safety + ")",
                watch.scan[3] >= 1 || (watch.safety != null && watch.safety.contains("held")));
    }
}
