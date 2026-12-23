package org.firstinspires.ftc.teamcode.commands;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.field.Alliance;

import java.util.List;

/** Test access to FloorCommands' package-private driveAround plan from other test packages. */
public final class FloorCommandsAccess {

    private FloorCommandsAccess() {
    }

    /** FloorCommands.Around, copied out. */
    public static final class Plan {
        public final List<double[]> before;
        public final double[] turn;
        public final List<double[]> after;

        Plan(FloorCommands.Around a) {
            before = a.before;
            turn = a.turn;
            after = a.after;
        }
    }

    public static Plan around(Pose from, Pose target, Alliance alliance) {
        FloorCommands.Around a = FloorCommands.around(from, target, alliance);
        return a == null ? null : new Plan(a);
    }
}
