package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.commands.AutoCommands;
import org.firstinspires.ftc.teamcode.commands.ShootCommands;
import org.firstinspires.ftc.teamcode.commands.TipCommands;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.vision.HiveState;

/**
 * 2 Tip auto. Stage 1: preloads at A, garden, garden balls at B (we assume A tipped, so B is up), deploy the flower
 * arm. Stage 2: flower 1 straight into the shooter at B, then the turret's OV9281 checks the hive from the cell-B
 * side: A up again = B made (the hive tipped back). Flower 2, then made = volley at A and park; missed (timeout or
 * UNKNOWN) = volley at B again and park. Routine for both alliances.
 */
@Configurable
public abstract class MainAuto2Tip extends MainAuto {

    /** Longest wait at the stage 2 check for the hive to read A up, ms. Leaves as soon as it does. */
    public static double CHECK_TIMEOUT_MS = 1500;

    /** False = skip the stage 2 check and always take the made route. Read when the routine starts. */
    public static boolean STAGE2_CHECK = true;

    /** Longest wait for the flower arm to finish deploying (about 1.4 s at the default speed), so it never hangs. */
    private static final double FLOWER_WAIT_CAP_MS = 2500;

    /** Keep intaking this long after each intake path ends. */
    private static final double INTAKE_AFTER_MS = 250;

    private final AutoRoute route;

    protected MainAuto2Tip(Robot robot, Alliance alliance, AutoRoute route) {
        super(robot, alliance, StartPose.of(route));
        this.route = route;
    }

    @Override
    protected Command routine() {
        // The check is at hivebcheck but the branch comes after flower 2, when the turret (and camera) is on cell A:
        // latch what the check saw.
        final boolean[] madeB = {true};
        Command check = STAGE2_CHECK
                ? TipCommands.waitForStateThen(robot.hive(), HiveState.A_UP, CHECK_TIMEOUT_MS,
                        Commands.instant(() -> madeB[0] = true),
                        Commands.instant(() -> madeB[0] = false))
                : Commands.instant(() -> madeB[0] = true);

        Command made = sequential(
                step("made-b", Commands.instant(() -> { })),
                step("hiveashoot", AutoCommands.drive(robot, route.hiveashoot())),
                step("hiveavolley", ShootCommands.volley(robot)),
                step("parkmade", AutoCommands.drive(robot, route.parkmade(), 50)));
        Command missed = sequential(
                step("missed-b", Commands.instant(() -> { })),
                step("hivebreshoot", AutoCommands.drive(robot, route.hivebreshoot())),
                step("hivebrevolley", ShootCommands.volley(robot)),
                step("parkmissed", AutoCommands.drive(robot, route.parkmissed())));

        return sequential(
                // Stage 1: no check; we assume the preloads tipped the hive (B up).
                step("preload-volley", ShootCommands.volley(robot)),
                step("intakegarden", AutoCommands.withSpeeds(robot,
                        AutoCommands.driveIntakingUnjam(robot, route.intakegarden()),
                        0, 100,
                        0.5, 30)),
                step("garden-intake", AutoCommands.intakeFor(robot, INTAKE_AFTER_MS)),
                // gardencheckpass and hivebshoot as one path: no stop at the check pass.
                step("hivebshoot", AutoCommands.drive(robot,
                        Paths.path(route.gardencheckpass(), route.hivebshoot()))),
                step("gardenvolley", ShootCommands.volley(robot)),
                step("flower-deploy", sequential(
                        Commands.instant(robot.flower::deploy),
                        Commands.waitUntil(robot.flower::atTarget).raceWith(Commands.waitMs(FLOWER_WAIT_CAP_MS)))),

                // Stage 2. Flower 1 balls go straight to the shooter: the feed runs both stages the whole drive.
                step("flowerintake", parallel(
                        AutoCommands.drive(robot, route.flowerintake(), 75),
                        ShootCommands.volleyFor(robot, ShootCommands.LONG_SHOOT_MS))),
                step("hivebcheck", AutoCommands.drive(robot, route.hivebcheck())),
                step("check-b", check),
                // Flower arm stays deployed through flower 2.
                step("flower2prep", AutoCommands.drive(robot, route.flower2prep())),
                step("flowertake", AutoCommands.driveIntakingUnjam(robot, route.flowertake(), 75)),
                step("flower2-intake", AutoCommands.intakeFor(robot, INTAKE_AFTER_MS)),
                step("flower-stow", Commands.instant(robot.flower::stow)),
                Commands.conditional(() -> madeB[0], made, missed),
                StepMarks.routineEnd());
    }
}
