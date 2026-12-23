package org.firstinspires.ftc.teamcode.autos;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.field.Alliance;

import dev.nextftc.robot.opmode.NextAutonomous;

@NextAutonomous(name = "Red Auto Quality Control Vision", preselectTeleop = "Main TeleOp")
public class RedAutoQualityControlVision extends MainAutoQualityControlVision {
    public RedAutoQualityControlVision(Robot robot) {
        super(robot, Alliance.RED, new QualityControlVisionRoute.Red());
    }
}
