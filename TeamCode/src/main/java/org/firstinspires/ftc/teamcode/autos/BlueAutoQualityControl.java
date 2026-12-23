package org.firstinspires.ftc.teamcode.autos;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.field.Alliance;

import dev.nextftc.robot.opmode.NextAutonomous;

@NextAutonomous(name = "Blue Auto Quality Control", preselectTeleop = "Main TeleOp")
public class BlueAutoQualityControl extends MainAutoQualityControl {
    public BlueAutoQualityControl(Robot robot) {
        super(robot, Alliance.BLUE, new QualityControlRoute.Blue());
    }
}
