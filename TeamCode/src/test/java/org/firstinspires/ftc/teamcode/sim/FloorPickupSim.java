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
import org.firstinspires.ftc.teamcode.vision.FakeBallFinder;
import org.firstinspires.ftc.teamcode.vision.FloorBall;

import java.util.List;
import java.util.function.BiConsumer;

import dev.nextftc.robot.opmode.NextOpMode;

/**
 * Test-only blue auto: FloorCommands.pickUp(robot, 4) from Pedro (110, 30, 0 deg) with a FakeBallFinder that returns
 * only the balls the camera view would show (FakeBallFinder.cameraView). FloorCommands' statics are reloaded per run, so the planned route reaches the test
 * through OpMode.blackboard (ROUTE_KEY, a double[][] of x, y, heading) when pickUp ends.
 */
public final class FloorPickupSim extends NextOpModeSim {

    public static final String ROUTE_KEY = "biobuzz.sim.floor.route";
    public static final double START_X = 110;
    public static final double START_Y = 30;
    public static final double START_HEADING = 0;

    @Override
    protected NextOpMode create(Robot robot) {
        return new Auto(robot);
    }

    private static final class Auto extends MainAuto {

        Auto(Robot robot) {
            super(robot, Alliance.BLUE, new Pose(START_X, START_Y, START_HEADING));
            FakeBallFinder finder = new FakeBallFinder();
            finder.cameraView = true;
            // Three blue-half balls in the camera view from the start pose, one on red's half (never in view here).
            finder.balls.add(new FloorBall(126, 26));
            finder.balls.add(new FloorBall(133, 34));
            finder.balls.add(new FloorBall(128, 36));
            finder.balls.add(new FloorBall(60, 30));
            robot.useBalls(finder);
        }

        @Override
        protected Command routine() {
            return sequential(
                    FloorCommands.pickUp(robot, 4),
                    Commands.instant(Auto::reportRoute),
                    Commands.instant(() -> mark(StepMarks.ROUTINE_END, StepMarks.END)));
        }

        @SuppressWarnings("unchecked")
        private static void mark(String id, String event) {
            Object sink = OpMode.blackboard.get(StepMarks.SINK_KEY);
            if (sink instanceof BiConsumer) {
                ((BiConsumer<String, String>) sink).accept(id, event);
            }
        }

        private static void reportRoute() {
            List<Pose> route = FloorCommands.lastRoute();
            double[][] out = new double[route.size()][];
            for (int i = 0; i < out.length; i++) {
                out[i] = new double[] {route.get(i).x(), route.get(i).y(), route.get(i).heading()};
            }
            OpMode.blackboard.put(ROUTE_KEY, out);
        }
    }
}
