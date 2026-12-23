package org.firstinspires.ftc.teamcode.autos;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.field.Alliance;

import dev.nextftc.robot.opmode.NextAutonomous;

@NextAutonomous(name = "Blue Auto Park", preselectTeleop = "Main TeleOp")
public class BlueAutoPark extends MainAutoPark {
    public BlueAutoPark(Robot robot) {
        super(robot, Alliance.BLUE, new ParkRoute.Blue());
    }
}
