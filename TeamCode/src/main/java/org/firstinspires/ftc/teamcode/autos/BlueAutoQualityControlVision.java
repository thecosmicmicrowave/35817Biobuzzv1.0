package org.firstinspires.ftc.teamcode.autos;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.field.Alliance;

import dev.nextftc.robot.opmode.NextAutonomous;

@NextAutonomous(name = "Blue Auto Quality Control Vision", preselectTeleop = "Main TeleOp")
public class BlueAutoQualityControlVision extends MainAutoQualityControlVision {
    public BlueAutoQualityControlVision(Robot robot) {
        super(robot, Alliance.BLUE, new QualityControlVisionRoute.Blue());
    }
}
