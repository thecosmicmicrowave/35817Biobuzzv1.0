package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.commands.AutoCommands;
import org.firstinspires.ftc.teamcode.commands.ShootCommands;
import org.firstinspires.ftc.teamcode.commands.TipCommands;
import org.firstinspires.ftc.teamcode.field.Alliance;

/**
 * Quality Control auto, from the audience side: curve off the wall to the shot spot in front of flower 1, deploying
 * the flower arm right away; wait there for the hive camera to see the hive tipped to cell B (B up), let it settle
 * TIP_SETTLE_MS, shoot the preloads at B, drive straight into flower 1 at FLOWER_SPEED_PERCENT intaking (the drive
 * gives up once stuck), back out, shoot again, stow the arm and park. Routine for both alliances.
 */
@Configurable
public abstract class MainAutoQualityControl extends MainAuto {

    /** Longest wait for the hive to read B up before the preload volley, ms. Shoots anyway when it runs out. */
    public static double TIP_WAIT_MS = 12000;

    /** Once the hive reads B up, wait this long for it to stop rocking before the preload volley, ms. */
    public static double TIP_SETTLE_MS = 1000;

    /** Flower 1 path speed, percent of full power. */
    public static double FLOWER_SPEED_PERCENT = 76;

    /** How far along the flower 1 path (0-1) the flower arm deploys (Quality Control Vision only). */
    public static double DEPLOY_AT_DONE = 0.25;

    /** Longest wait for the flower arm to finish deploying, ms, so it never hangs. */
    public static double FLOWER_WAIT_CAP_MS = 2500;

    /** Keep intaking this long after the flower 1 path ends, ms. */
    public static double INTAKE_AFTER_MS = 250;

    /** Stow the flower arm this long after starting to back out of flower 1, ms. */
    public static double STOW_AFTER_MS = 600;

    private final QualityControlRoute route;

    protected MainAutoQualityControl(Robot robot, Alliance alliance, QualityControlRoute route) {
        super(robot, alliance, StartPose.of(route));
        this.route = route;
    }

    @Override
    protected Command routine() {
        return sequential(
                step("toshoot", parallel(
                        Commands.instant(robot.flower::deploy),
                        AutoCommands.drive(robot, route.toshoot()))),
                step("check-tip-b", TipCommands.waitUntilTippedThen(robot.hive(), TIP_WAIT_MS,
                        Commands.waitMs(TIP_SETTLE_MS), Commands.instant(() -> { }))),
                step("preload-volley", ShootCommands.preloadVolley(robot)),
                // Deployed since toshoot: normally already there.
                step("flower-deploy",
                        Commands.waitUntil(robot.flower::atTarget).raceWith(Commands.waitMs(FLOWER_WAIT_CAP_MS))),
                step("flowerintake", AutoCommands.driveIntakingUnjam(robot, route.flowerintake(),
                        FLOWER_SPEED_PERCENT)),
                step("flower1-intake", AutoCommands.intakeFor(robot, INTAKE_AFTER_MS)),
                step("flower1backout", parallel(
                        AutoCommands.drive(robot, route.flower1backout()),
                        Commands.waitMs(STOW_AFTER_MS).then(Commands.instant(robot.flower::stow)))),
                step("flower1-volley", ShootCommands.plant(robot).then(ShootCommands.volley(robot))),
                step("park", AutoCommands.drive(robot, route.park())),
                StepMarks.routineEnd());
    }
}
