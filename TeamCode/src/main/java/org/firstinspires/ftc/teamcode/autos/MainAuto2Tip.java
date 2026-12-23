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
import org.firstinspires.ftc.teamcode.vision.HiveState;

/**
 * 2 Tip auto. Stage 1: preloads at A, garden, garden balls at B (we assume A tipped, so B is up), deploy the flower
 * arm. Stage 2: flower 1 (intake, back out to the hive B spot, shoot at B), then the turret's OV9281 watches the hive
 * from the cell-B side while the robot drives to flower 2 (no stop to wait): A up again = B made (the hive tipped back). Flower 2, then made = volley at A and park; missed (timeout or
 * UNKNOWN) = volley at B again and park. Routine for both alliances.
 */
@Configurable
public abstract class MainAuto2Tip extends MainAuto {

    /** False = skip the stage 2 check and always take the made route. Read when the routine starts. */
    public static boolean STAGE2_CHECK = true;

    /**
     * Second look, after flower 2 with the turret (and camera) on cell A: wait up to this long, ms, for the hive to read
     * A up. Cell A seen there = A up = B made, even if the first check (on the way to flower 2) timed out. Not seeing A never
     * overrides the first check (A may just be out of view).
     */
    public static double SECOND_LOOK_MS = 800;

    /** Longest wait for the flower arm to finish deploying (about 1.4 s at the default speed), so it never hangs. */
    private static final double FLOWER_WAIT_CAP_MS = 2500;

    /** Each flower's drive in (aimed past the flower, see the paths) lasts at most this long, ms, intaking. */
    public static double FLOWER_DRIVE_MS = 1000;

    /** Then the robot holds where it got to and keeps intaking this long, ms, sitting in the flower. */
    public static double FLOWER_SIT_MS = 500;

    /** Keep intaking this long after each intake path ends. */
    private static final double INTAKE_AFTER_MS = 250;

    private final AutoRoute route;

    protected MainAuto2Tip(Robot robot, Alliance alliance, AutoRoute route) {
        super(robot, alliance, StartPose.of(route));
        this.route = route;
    }

    /** Stow the flower arm this long after starting to drive away from flower 2 (clear of the flower), ms. */
    public static double STOW_AFTER_MS = 600;


    /**
     * Drives while watching the hive: a decision made after start[0]'s count that reads A up sets madeB. Ends when the
     * drive ends; never waits for the hive.
     */
    private Command driveWatchingForAUp(Command drive, boolean[] madeB, long[] start) {
        final boolean[] driven = {false};
        return sequential(
                Commands.instant(() -> driven[0] = false),
                parallel(
                        drive.then(Commands.instant(() -> driven[0] = true)),
                        Commands.waitUntil(() -> {
                            if (robot.hive().state() == HiveState.A_UP
                                    && (robot.hive().decisionCount() < 0 || robot.hive().decisionCount() > start[0])) {
                                madeB[0] = true;
                            }
                            return madeB[0] || driven[0];
                        })));
    }

    /** Flower 2's arm stows once the robot has moved out of the flower. */
    private Command stowOutOfFlower() {
        return Commands.waitMs(STOW_AFTER_MS).then(Commands.instant(robot.flower::stow));
    }

    @Override
    protected Command routine() {
        // The check starts after the flower 1 volley and watches while driving straight to flower 2 (no wait: tip detection is quick); the
        // branch comes after flower 2, when the turret (and camera) is on cell A. Latch what the check saw.
        final boolean checking = STAGE2_CHECK;
        final boolean[] madeB = {true};
        final long[] checkStart = {0};
        Command check = Commands.instant(() -> {
            checkStart[0] = robot.hive().decisionCount();
            madeB[0] = !checking; // check off = always the made route
        });

        Command made = sequential(
                step("made-b", Commands.instant(() -> { })),
                step("hiveashoot", parallel(AutoCommands.drive(robot, route.hiveashoot()), stowOutOfFlower())),
                step("hiveavolley", ShootCommands.settledVolley(robot)),
                step("parkmade", AutoCommands.drive(robot, route.parkmade())));
        Command missed = sequential(
                step("missed-b", Commands.instant(() -> { })),
                step("hivebreshoot", parallel(AutoCommands.drive(robot, route.hivebreshoot()), stowOutOfFlower())),
                step("hivebrevolley", ShootCommands.settledVolley(robot)),
                step("parkmissed", AutoCommands.drive(robot, route.parkmissed())));

        return sequential(
                // Stage 1: no check; we assume the preloads tipped the hive (B up).
                step("preload-volley", ShootCommands.preloadVolley(robot)),
                step("intakegarden", AutoCommands.withSpeeds(robot,
                        AutoCommands.driveIntakingUnjam(robot, route.intakegarden()),
                        0, 100,
                        0.5, 30)),
                step("garden-intake", AutoCommands.intakeFor(robot, INTAKE_AFTER_MS)),
                // Garden straight to the hive B spot: one curve, no hive check.
                step("hivebshoot", AutoCommands.drive(robot, route.hivebshoot())),
                // Wait for the robot to stop moving on the shot spot (not a fixed time).
                step("garden-settle", ShootCommands.waitUntilStill(robot)),
                step("gardenvolley", ShootCommands.volley(robot)),
                step("flower-deploy", sequential(
                        Commands.instant(robot.flower::deploy),
                        Commands.waitUntil(robot.flower::atTarget).raceWith(Commands.waitMs(FLOWER_WAIT_CAP_MS)))),

                // Stage 2. Flower 1: intake inside the flower, back out to the hive B spot, then shoot (old 2 Tip).
                step("flowerintake", AutoCommands.driveIntakingFor(robot, route.flowerintake(), 75,
                        FLOWER_DRIVE_MS, FLOWER_SIT_MS)),
                step("flower1backout", AutoCommands.drive(robot, route.flower1backout())),
                step("flower1-volley", ShootCommands.settledVolley(robot)),
                step("check-b", check),
                // Flower arm stays deployed through flower 2.
                step("flower2prep", checking
                        ? driveWatchingForAUp(AutoCommands.drive(robot, route.flower2prep()), madeB, checkStart)
                        : AutoCommands.drive(robot, route.flower2prep())),
                step("flowertake", AutoCommands.driveIntakingFor(robot, route.flowertake(), 75,
                        FLOWER_DRIVE_MS, FLOWER_SIT_MS)),
                // Only a decision made during this look counts (the hive state is latched, see TipJudge).
                step("check-a", STAGE2_CHECK
                        ? TipCommands.waitForStateThen(robot.hive(), HiveState.A_UP, SECOND_LOOK_MS,
                                Commands.instant(() -> madeB[0] = true),
                                Commands.instant(() -> { }))
                        : Commands.instant(() -> { })),
                Commands.conditional(() -> madeB[0], made, missed),
                StepMarks.routineEnd());
    }
}
