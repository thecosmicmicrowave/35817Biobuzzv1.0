package org.biobuzz.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.autos.StepMarks;
import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.sim.FloorPickupSim;
import org.horizon36596.simloop.opmode.OpModePhase;
import org.horizon36596.simloop.opmode.OpModeRunResult;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.function.BiConsumer;

/**
 * FloorCommands.pickUp(robot, 4) on the sim robot, blue half, from Pedro (110, 30, 0 deg), with a fake finder that
 * sees only what the camera view would show: three blue-half balls in view from the start, one on red's half. The routine must end inside the auto
 * period, end within 6 in of the last planned target, plan 3 targets, and on every tick keep the centre on blue's
 * half (x >= 70.75) and the footprint inside the walls (0.5 in tolerance) and off the hive frame.
 */
public class FloorPickupSimTest {

    private static final double AUTO_S = 30.0;
    private static final double WALL_TOLERANCE_IN = 0.5;
    private static final double MIN_X = 70.75;
    private static final double END_IN = 6;
    private static final double HEADING_ERR_DEG = 10;
    private static final double ARRIVE_IN = 1.5;

    private double[] savedFrame;

    @Before
    public void setUp() {
        savedFrame = new double[] {Field.FRAME_MIN_X, Field.FRAME_MAX_X, Field.FRAME_MIN_Y, Field.FRAME_MAX_Y};
        Field.FRAME_MIN_X = 52.5 - (144 - Field.SIZE_IN) / 2;
        Field.FRAME_MAX_X = 91.5 - (144 - Field.SIZE_IN) / 2;
        Field.FRAME_MIN_Y = 47.3 - (144 - Field.SIZE_IN) / 2;
        Field.FRAME_MAX_Y = 96.7 - (144 - Field.SIZE_IN) / 2;
    }

    @After
    public void tearDown() {
        Field.FRAME_MIN_X = savedFrame[0];
        Field.FRAME_MAX_X = savedFrame[1];
        Field.FRAME_MIN_Y = savedFrame[2];
        Field.FRAME_MAX_Y = savedFrame[3];
    }

    /** One run's step sink and per-tick watcher. */
    private static final class Watch implements BiConsumer<String, String> {
        final BiobuzzSim sim = new BiobuzzSim();
        double activeStart = Double.NaN;
        double endTime = Double.NaN;
        boolean ended;
        double minX = Double.MAX_VALUE;
        int ticksPastWall;
        int ticksOnFrame;
        String firstBad = null;
        final List<double[]> samples = new ArrayList<>();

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
            samples.add(new double[] {px, py, ph});
            if (!Field.insideWalls(px, py, ph, -WALL_TOLERANCE_IN)) {
                ticksPastWall++;
                if (firstBad == null) {
                    firstBad = String.format("past a wall at (%.2f, %.2f, %.1f deg)", px, py, Math.toDegrees(ph));
                }
            }
            if (!Field.clearOfFrame(px, py, ph, 0)) {
                ticksOnFrame++;
                if (firstBad == null) {
                    firstBad = String.format("on the frame at (%.2f, %.2f, %.1f deg)", px, py, Math.toDegrees(ph));
                }
            }
        }
    }

    @Test
    public void pickUpDrivesTheBlueHalfRouteThroughThreeBalls() {
        final Watch watch = new Watch();
        watch.sim.placeAt(FloorPickupSim.START_X, FloorPickupSim.START_Y, FloorPickupSim.START_HEADING);
        Object savedSteps = AutoSimTest.swapIn(StepMarks.SINK_KEY, watch);
        Object savedRoute = AutoSimTest.swapIn(FloorPickupSim.ROUTE_KEY, null);
        double[][] route;
        OpModeRunResult result;
        try {
            result = watch.sim.runner(FloorPickupSim.class, dt -> watch.afterStep())
                    .gamepads((phase, tickInPhase, gamepad1, gamepad2) -> watch.onTick(phase, tickInPhase))
                    .run();
            route = (double[][]) OpMode.blackboard.get(FloorPickupSim.ROUTE_KEY);
        } finally {
            AutoSimTest.putBack(StepMarks.SINK_KEY, savedSteps);
            AutoSimTest.putBack(FloorPickupSim.ROUTE_KEY, savedRoute);
        }
        double x = watch.sim.pedroX();
        double y = watch.sim.pedroY();
        StringBuilder where = new StringBuilder();
        if (route != null) {
            for (double[] t : route) {
                where.append(String.format(" (%.1f, %.1f, %.0f deg)", t[0], t[1], Math.toDegrees(t[2])));
            }
        }
        System.out.printf("FloorPickupSim: routine-end %s s of %.0f, end pose (%.2f, %.2f, %.1f deg), route%s,"
                        + " min x %.2f, warnings %s%n",
                watch.ended ? String.format("%.2f", watch.endTime) : "never", AUTO_S, x, y,
                Math.toDegrees(watch.sim.heading()), where, watch.minX, result.warnings());

        assertTrue("routine-end never came; end pose (" + x + ", " + y + "), route" + where, watch.ended);
        assertTrue("routine-end at " + watch.endTime + " s, not before " + AUTO_S, watch.endTime < AUTO_S);
        assertNotNull("pickUp reported no route", route);
        assertEquals("route targets:" + where, 3, route.length);
        double[] last = route[route.length - 1];
        double off = Math.hypot(x - last[0], y - last[1]);
        assertTrue(String.format("ends %.2f in from the last target (%.2f, %.2f), at (%.2f, %.2f)", off, last[0],
                last[1], x, y), off <= END_IN);
        assertTrue("robot centre crossed to red: min x " + watch.minX, watch.minX >= MIN_X);
        // On arrival at each target (the first tick within ARRIVE_IN of it, after the previous arrival) the heading
        // must be the leg's heading.
        StringBuilder errs = new StringBuilder();
        int from = 0;
        for (double[] t : route) {
            int found = -1;
            for (int i = from; i < watch.samples.size() && found < 0; i++) {
                double[] s = watch.samples.get(i);
                if (Math.hypot(s[0] - t[0], s[1] - t[1]) <= ARRIVE_IN) {
                    found = i;
                }
            }
            assertTrue(String.format("never got within %.1f in of target (%.1f, %.1f)", ARRIVE_IN, t[0], t[1]),
                    found >= 0);
            from = found;
            double[] nearest = watch.samples.get(found);
            double nearestDist = Math.hypot(nearest[0] - t[0], nearest[1] - t[1]);
            double err = Math.abs(Math.toDegrees(Math.atan2(Math.sin(nearest[2] - t[2]), Math.cos(nearest[2] - t[2]))));
            errs.append(String.format(" %.1f deg (%.1f in off)", err, nearestDist));
            assertTrue(String.format("heading error %.1f deg at target (%.1f, %.1f), %.1f in off", err, t[0], t[1],
                    nearestDist), err < HEADING_ERR_DEG);
        }
        System.out.println("FloorPickupSim: heading error at each target:" + errs);
        assertEquals("ticks past a wall (" + watch.firstBad + ")", 0, watch.ticksPastWall);
        assertEquals("ticks on the hive frame (" + watch.firstBad + ")", 0, watch.ticksOnFrame);
    }
}
