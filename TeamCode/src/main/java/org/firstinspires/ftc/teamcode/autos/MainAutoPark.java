package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.commands.AutoCommands;
import org.firstinspires.ftc.teamcode.commands.ShootCommands;
import org.firstinspires.ftc.teamcode.field.Alliance;

/** Park auto: shoots the preloads from the audience-side corner, then drives out of the corner. */
public abstract class MainAutoPark extends MainAuto {

    private final ParkRoute route;

    protected MainAutoPark(Robot robot, Alliance alliance, ParkRoute route) {
        super(robot, alliance, StartPose.of(route));
        this.route = route;
    }

    @Override
    protected Command routine() {
        return sequential(
                step("park", AutoCommands.drive(robot, route.park())),
                StepMarks.routineEnd());
    }
}
