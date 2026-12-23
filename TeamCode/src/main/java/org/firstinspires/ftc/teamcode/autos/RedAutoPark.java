package org.firstinspires.ftc.teamcode.autos;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.field.Alliance;

import dev.nextftc.robot.opmode.NextAutonomous;

@NextAutonomous(name = "Red Auto Park", preselectTeleop = "Main TeleOp")
public class RedAutoPark extends MainAutoPark {
    public RedAutoPark(Robot robot) {
        super(robot, Alliance.RED, new ParkRoute.Red());
    }
}
