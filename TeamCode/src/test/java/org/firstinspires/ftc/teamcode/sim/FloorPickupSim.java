package org.firstinspires.ftc.teamcode.sim;

import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.autos.MainAuto;
import org.firstinspires.ftc.teamcode.autos.StepMarks;
import org.firstinspires.ftc.teamcode.commands.FloorCommands;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.vision.BallCurve;
import org.firstinspires.ftc.teamcode.vision.BallGeometry;
import org.firstinspires.ftc.teamcode.vision.BallPicker;
import org.firstinspires.ftc.teamcode.vision.FakeBallFinder;
import org.firstinspires.ftc.teamcode.vision.FloorBall;

import java.util.List;
import java.util.function.BiConsumer;

import dev.nextftc.robot.opmode.NextOpMode;

/**
 * Test-only blue auto: FloorCommands.pickUp(robot, 4) from START with a FakeBallFinder holding BALLS. This one keeps
 * the camera-view filter on (FakeBallFinder.cameraView); {@link TurnFirst} starts facing away from its balls.
 * FloorCommands' statics are reloaded per run, so the plan reaches the test through OpMode.blackboard when pickUp
 * ends: ROUTE_KEY = the aim points in order (double[][] of x, y, heading), COVERED_KEY = the balls the plan sweeps
 * (x, y), END_KEY = the curve's run-past end P(n+1) (x, y, heading),
 * POINTS_KEY = the sampled curve (double[][] of x, y, heading; the first heading is the drive's start heading).
 */
public class FloorPickupSim extends NextOpModeSim {

    public static final String ROUTE_KEY = "biobuzz.sim.floor.route";
    public static final String END_KEY = "biobuzz.sim.floor.end";
    public static final String POINTS_KEY = "biobuzz.sim.floor.points";
    public static final String COVERED_KEY = "biobuzz.sim.floor.covered";
    /** int[] {scan looks, balls seen, plans switched to while driving, safety re-plans}. */
    public static final String SCAN_KEY = "biobuzz.sim.floor.scan";
    /** String: why the last safety re-plan or hold came ("" = none). */
    public static final String SAFETY_KEY = "biobuzz.sim.floor.safety";
    /** Fix 10: the driven plan's stage lines (FloorCommands.stageLines: back-ups, turns, balls). */
    public static final String STAGE_LINES_KEY = "biobuzz.sim.floor.stagelines";
    /** String[]: the camera watch's telemetry lines at the end. */
    public static final String WATCH_KEY = "biobuzz.sim.floor.watch";
    /** int[]: aim points per stage. */
    public static final String STAGES_KEY = "biobuzz.sim.floor.stages";
    /** double[][]: the balls the last stage takes (x, y). */
    public static final String LAST_COVERED_KEY = "biobuzz.sim.floor.lastcovered";
    /** x, y, heading (rad). */
    public static final double[] START = {110, 30, Math.PI / 2};
    /** Three blue-half balls in the camera view from START, one on red's half (never in view here). */
    public static final double[][] BALLS = {{108, 50}, {113, 68}, {109, 86}, {60, 30}};

    /**
     * Facing up the field with both balls off to the right, 86 and 76 deg off the heading (more than
     * BallPicker.START_TURN_DEG): the plan turns in place first. The view filter is off here: no ball inside the
     * camera's +-27 deg can be 45 deg off the heading, so a real look never needs the start turn.
     */
    public static final class TurnFirst extends FloorPickupSim {
        public static final double[] START = {95, 30, Math.PI / 2};
        public static final double[][] BALLS = {{108, 31}, {120, 34}};

        @Override
        protected NextOpMode create(Robot robot) {
            return new Auto(robot, START, BALLS, false);
        }
    }

    /**
     * The user's case: four balls in a loose column straight ahead, 3.5-4 in either side of the heading line, all in
     * the camera view. One near-straight pass should sweep them all.
     */
    public static final class Column extends FloorPickupSim {
        public static final double[] START = {110, 30, Math.PI / 2};
        public static final double[][] BALLS = {{106.5, 47}, {113.8, 56}, {106.2, 66}, {113.5, 77}, {60, 30}};

        @Override
        protected NextOpMode create(Robot robot) {
            return new Auto(robot, START, BALLS, true);
        }
    }

    /**
     * The scan: facing +x, two balls in the camera view and two more up and to the left that only show once the
     * robot has turned SCAN_LEFT_DEG left (33 and 41 deg off the start heading, 8 and 18 deg off the scan heading).
     */
    public static final class Scan extends FloorPickupSim {
        public static final double[] START = {92, 25, 0};
        public static final double[][] BALLS = {{109, 26}, {114, 29}, {118, 38}, {124, 48}, {60, 30}};

        @Override
        protected NextOpMode create(Robot robot) {
            return new Auto(robot, START, BALLS, true);
        }
    }

    /**
     * Two pairs far apart sideways: one pair in the camera view at the start heading, the other found by the scan's
     * right look. No single safe curve takes all four (it takes one pair), so the plan has two stages.
     */
    public static class Stages extends FloorPickupSim {
        public static final double[] START = {115, 20, Math.PI / 2};
        // 2026-12-03: the pair moved from x 105 to 108: at 105 the robot over them was on the hive rail's border.
        public static final double[][] BALLS = {{108, 50}, {108, 58}, {128, 40}, {128, 48}, {60, 30}};

        @Override
        protected NextOpMode create(Robot robot) {
            return new Auto(robot, START, BALLS, true);
        }
    }

    /** The Limelight's timing: frames captured every CAMERA_FRAME_MS, reaching the code CAMERA_LATENCY_MS later. */
    public static final double CAMERA_LATENCY_MS = 118;
    public static final double CAMERA_FRAME_MS = 60;

    /** Scan with the camera's latency and frame rate: the left balls are only seen mid-sweep, while turning. */
    public static final class ScanCamera extends FloorPickupSim {
        @Override
        protected NextOpMode create(Robot robot) {
            return new Auto(robot, Scan.START, Scan.BALLS, true, 1, CAMERA_LATENCY_MS, CAMERA_FRAME_MS);
        }
    }

    /** ScanCamera, but each frame placed with the pose when it is read (the old rule): balls seen mid-turn land off. */
    public static final class ScanCameraOldRule extends FloorPickupSim {
        @Override
        protected NextOpMode create(Robot robot) {
            Auto auto = new Auto(robot, Scan.START, Scan.BALLS, true, 1, CAMERA_LATENCY_MS, CAMERA_FRAME_MS);
            auto.finder.captureIsPoll = true;
            return auto;
        }
    }

    /** Column with the camera's latency and frame rate (no sweep: the stationary first look only). */
    public static final class ColumnCamera extends FloorPickupSim {
        @Override
        protected NextOpMode create(Robot robot) {
            return new Auto(robot, Column.START, Column.BALLS, true, 1, CAMERA_LATENCY_MS, CAMERA_FRAME_MS);
        }
    }

    /** Stages with the camera's latency and frame rate. */
    public static final class StagesCamera extends FloorPickupSim {
        @Override
        protected NextOpMode create(Robot robot) {
            return new Auto(robot, Stages.START, Stages.BALLS, true, 1, CAMERA_LATENCY_MS, CAMERA_FRAME_MS);
        }
    }

    /**
     * The robot report (Fix 7): four balls in a row ahead and a fifth 4 in past the fourth, inside the opening, with
     * room for 4. Stopping 3 in past the fourth left the fifth in front of the running rollers: it took 5. Starting
     * 21 in short of the first ball so all five are in the camera's view (a ball under ~10.5 in from the lens is not).
     */
    public static final class RowOfFive extends FloorPickupSim {
        public static final double[] START = {110, 24, Math.PI / 2};
        public static final double[][] BALLS = {{110, 45}, {110, 53}, {110, 61}, {110, 69}, {111, 73}, {60, 30}};

        @Override
        protected NextOpMode create(Robot robot) {
            return new Auto(robot, START, BALLS, true, 1, CAMERA_LATENCY_MS, CAMERA_FRAME_MS);
        }
    }

    /**
     * Fix 9, the robot report: three balls in a column ahead and, past them, three touching balls side by side that
     * the camera sees as ONE ball until the lens is within REVEAL_IN of them. A lone ball up and to the right gives a
     * 4-ball plan without the cluster. The first plan runs through the "one ball" (4 planned); once it splits, the
     * rest of that plan would take more than the room left, and the safety re-plan should take the lone ball instead.
     */
    public static class Cluster extends FloorPickupSim {
        public static final double[] START = {110, 24, Math.PI / 2};
        public static final double[][] BALLS = {{110, 45}, {110, 55}, {110, 65}, {122, 74}, {60, 30}};
        public static final double[][] CLUSTER = {{107.2, 82}, {110, 82}, {112.8, 82}};
        /**
         * 40 in, mid-band: 33 to 48 all pass. The split must be in the tracker by the check at y 52 (checks come every
         * REPLAN_MIN_MS, about 18 in apart at PICKUP_PCT). At 30 in it lands just after that check and the next one
         * (y 71) is too late: 4 + 2.
         */
        public static final double REVEAL_IN = 40;
        /**
         * Pickup power for the cluster runs. At the shipped 85% the sim robot passes BallTracker.MAX_LOOK_SPEED_IN_S
         * 4 in into the drive and every frame until it slows near the end is dropped as blurred, so nothing new is
         * ever seen while driving (see the Fix 9 report). Set here, inside the run (FloorCommands is reloaded per run).
         */
        public static final double PICKUP_PCT = 45;

        @Override
        protected NextOpMode create(Robot robot) {
            FloorCommands.PICKUP_PCT = PICKUP_PCT;
            // Tuned with the camera seeing 72 in out (the cluster is ~58 in from the start).
            BallGeometry.MAX_RANGE_IN = 72;
            Auto auto = new Auto(robot, START, BALLS, true, 1, CAMERA_LATENCY_MS, CAMERA_FRAME_MS);
            auto.addCluster(CLUSTER, REVEAL_IN);
            return auto;
        }
    }

    /**
     * Cluster without the lone ball: no 4-ball plan exists once it splits (the cluster comes whole: a pass at one of
     * its balls takes all three or pushes one), so the robot must stop short with fewer than 4.
     */
    public static final class ClusterNoSide extends FloorPickupSim {
        public static final double[][] BALLS = {{110, 45}, {110, 55}, {110, 65}, {60, 30}};

        @Override
        protected NextOpMode create(Robot robot) {
            FloorCommands.PICKUP_PCT = Cluster.PICKUP_PCT;
            BallGeometry.MAX_RANGE_IN = 72;
            Auto auto = new Auto(robot, Cluster.START, BALLS, true, 1, CAMERA_LATENCY_MS, CAMERA_FRAME_MS);
            auto.addCluster(Cluster.CLUSTER, Cluster.REVEAL_IN);
            return auto;
        }
    }

    /** The main layout (both sides swept, then back) with the camera's latency and frame rate. */
    public static final class MainCamera extends FloorPickupSim {
        @Override
        protected NextOpMode create(Robot robot) {
            return new Auto(robot, START, BALLS, true, 1, CAMERA_LATENCY_MS, CAMERA_FRAME_MS);
        }
    }

    /**
     * Balls only visible mid-sweep and one revealed mid-drive, with the camera's latency: from START two balls are in
     * view ahead, one is 40 deg right (seen only while sweeping right), and one far up the field is past the camera's
     * range until the robot has driven toward it. The first plan takes three; the far one is added while driving.
     */
    public static final class Reveal extends FloorPickupSim {
        public static final double[] START = {110, 30, Math.PI / 2};
        public static final double[][] BALLS = {{108, 50}, {113, 66}, {122, 48}, {111, 110}, {60, 30}};

        @Override
        protected NextOpMode create(Robot robot) {
            return new Auto(robot, START, BALLS, true, 1, CAMERA_LATENCY_MS, CAMERA_FRAME_MS);
        }
    }

    /** Stages with a camera whose every look takes several loops (as the Limelight's incremental look does). */
    public static final class SlowLookStages extends Stages {
        @Override
        protected NextOpMode create(Robot robot) {
            return new Auto(robot, START, BALLS, true, 4);
        }
    }

    /** Stages with BallPicker.practice on (no virtual field), as Floor Pickup Test on practice tiles. */
    public static final class PracticeStages extends Stages {
        @Override
        protected NextOpMode create(Robot robot) {
            // Fix 10: practice mode set after the auto is built (MainAuto's constructor turned it off before).
            return practice(new Auto(robot, START, BALLS, true));
        }
    }

    /**
     * Fix 10, the robot case on practice tiles: a left pair and a right pair too tight for one curve or a turn in
     * place; the plan takes the left pair, backs up, then takes the right pair.
     */
    public static class PracticeTight extends FloorPickupSim {
        public static final double[] START = {110, 30, Math.PI / 2};
        public static final double[][] BALLS = {{107.5, 54.3}, {114.0, 59.2}, {101.2, 58.6}, {113.4, 69.1}};

        @Override
        protected NextOpMode create(Robot robot) {
            return practice(new Auto(robot, START, BALLS, true));
        }
    }

    /**
     * PracticeTight from start y 40, every ball seen (no camera view: from here the fake camera's view sees only 3 of
     * the 4, so the plan would be for 3; this run checks the 4-ball plan from y 40 drives).
     */
    public static final class PracticeTight40 extends PracticeTight {
        public static final double[] START = {110, 40, Math.PI / 2};

        @Override
        protected NextOpMode create(Robot robot) {
            return practice(new Auto(robot, START, BALLS, false));
        }
    }

    /**
     * Practice mode on for this run. Set AFTER the auto is built: MainAuto's constructor turns practice mode off (an
     * auto never runs in it). The sim test turns it off again after each run.
     */
    static NextOpMode practice(NextOpMode auto) {
        BallPicker.practice = true;
        return auto;
    }

    @Override
    protected NextOpMode create(Robot robot) {
        return new Auto(robot, START, BALLS, true);
    }

    private static final class Auto extends MainAuto {
        final FakeBallFinder finder;

        Auto(Robot robot, double[] start, double[][] balls, boolean cameraView) {
            this(robot, start, balls, cameraView, 1);
        }

        Auto(Robot robot, double[] start, double[][] balls, boolean cameraView, int pollsPerLook) {
            this(robot, start, balls, cameraView, pollsPerLook, 0, 0);
        }

        /** latencyMs / frameMs: the fake camera's capture-to-hub latency and frame period (0, 0 = instant). */
        Auto(Robot robot, double[] start, double[][] balls, boolean cameraView, int pollsPerLook, double latencyMs,
             double frameMs) {
            super(robot, Alliance.BLUE, new Pose(start[0], start[1], start[2]));
            finder = new FakeBallFinder();
            finder.cameraView = cameraView;
            finder.pollsPerLook = pollsPerLook;
            finder.latencyMs = latencyMs;
            finder.frameMs = frameMs;
            finder.truePose = robot::pose;
            for (double[] b : balls) {
                finder.balls.add(new FloorBall(b[0], b[1]));
            }
            robot.useBalls(finder);
        }

        /** A touching cluster seen as one ball until the lens is within revealIn of its middle. */
        void addCluster(double[][] cluster, double revealIn) {
            List<FloorBall> c = new java.util.ArrayList<>();
            for (double[] b : cluster) {
                c.add(new FloorBall(b[0], b[1]));
            }
            finder.clusters.add(c);
            finder.revealRangeIn = revealIn;
        }

        @Override
        protected Command routine() {
            return sequential(
                    FloorCommands.pickUp(robot, 4),
                    Commands.instant(Auto::reportPlan),
                    Commands.instant(() -> mark(StepMarks.ROUTINE_END, StepMarks.END)));
        }

        @SuppressWarnings("unchecked")
        private static void mark(String id, String event) {
            Object sink = OpMode.blackboard.get(StepMarks.SINK_KEY);
            if (sink instanceof BiConsumer) {
                ((BiConsumer<String, String>) sink).accept(id, event);
            }
        }

        private static void reportPlan() {
            OpMode.blackboard.put(ROUTE_KEY, toArray(FloorCommands.lastRoute()));
            List<BallCurve> stages = FloorCommands.lastStages();
            int[] aimsPerStage = new int[stages.size()];
            for (int i = 0; i < aimsPerStage.length; i++) {
                aimsPerStage[i] = stages.get(i).aimCount();
            }
            OpMode.blackboard.put(STAGES_KEY, aimsPerStage);
            List<FloorBall> lastTaken = stages.isEmpty() ? java.util.Collections.<FloorBall>emptyList()
                    : stages.get(stages.size() - 1).covered();
            double[][] last = new double[lastTaken.size()][];
            for (int i = 0; i < last.length; i++) {
                last[i] = new double[] {lastTaken.get(i).x, lastTaken.get(i).y};
            }
            OpMode.blackboard.put(LAST_COVERED_KEY, last);
            List<FloorBall> covered = FloorCommands.lastCovered();
            double[][] taken = new double[covered.size()][];
            for (int i = 0; i < taken.length; i++) {
                taken[i] = new double[] {covered.get(i).x, covered.get(i).y};
            }
            OpMode.blackboard.put(COVERED_KEY, taken);
            OpMode.blackboard.put(SCAN_KEY, new int[] {FloorCommands.lastScanLooks(), FloorCommands.lastSeen().size(),
                    FloorCommands.lastReplans(), FloorCommands.lastSafetyReplans()});
            OpMode.blackboard.put(SAFETY_KEY, FloorCommands.lastSafetyReason());
            OpMode.blackboard.put(STAGE_LINES_KEY, FloorCommands.stageLines(stages).toArray(new String[0]));
            OpMode.blackboard.put(WATCH_KEY, FloorCommands.lastWatchLines().toArray(new String[0]));
            List<Pose> points = FloorCommands.lastPathPoints();
            OpMode.blackboard.put(POINTS_KEY, toArray(points));
            if (!points.isEmpty()) {
                Pose end = points.get(points.size() - 1);
                OpMode.blackboard.put(END_KEY, new double[] {end.x(), end.y(), end.heading()});
            }
        }

        private static double[][] toArray(List<Pose> poses) {
            double[][] out = new double[poses.size()][];
            for (int i = 0; i < out.length; i++) {
                out[i] = new double[] {poses.get(i).x(), poses.get(i).y(), poses.get(i).heading()};
            }
            return out;
        }
    }
}
