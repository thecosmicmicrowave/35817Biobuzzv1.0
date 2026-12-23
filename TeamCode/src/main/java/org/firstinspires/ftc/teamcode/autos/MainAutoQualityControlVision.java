package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.commands.AutoCommands;
import org.firstinspires.ftc.teamcode.commands.FloorCommands;
import org.firstinspires.ftc.teamcode.commands.ShootCommands;
import org.firstinspires.ftc.teamcode.commands.TipCommands;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.vision.HiveState;

/**
 * Quality Control Vision auto: Quality Control (wait for B up, preloads at B, flower 1, back out, shoot at B), then
 * out to point2 to watch the hive. Our tip = the hive read B up and then A up (our balls tipped B down); seen within
 * TIP_WATCH_MS = wait BALL_SETTLE_MS for the spilled pollen to settle, then the floor pickup (up to PICKUP_BALLS).
 * Short of PICKUP_BALLS (and before MORE_SCANS_CUTOFF_S): back at point2, turn 135 deg left to face the back corner
 * and pick up; still short: drive to the second scan spot facing the wall and pick up there; still short: turn round
 * there to face under the hive and pick up again.
 * Then wait for the alliance to tip A (B up again), wait ALLIANCE_SETTLE_MS, drive back to the start pose (around the
 * hive rails and flower 1, facing 270), shoot at B and park. Every miss parks: no tip in time = park at point3; no pollen planned,
 * or no alliance tip by SHOOT_CUTOFF_S = park at point3 from wherever the pickup ended. Routine for both alliances.
 */
@Configurable
public abstract class MainAutoQualityControlVision extends MainAuto {

    /** At point2, longest wait for our tip (B up, then A up), ms. Not seen = park. */
    public static double TIP_WATCH_MS = 7000;

    /** After our tip, wait this long for the spilled pollen to settle before the floor scan, ms. */
    public static double BALL_SETTLE_MS = 3000;

    /** Most balls the floor pickup takes (the hopper is empty after the flower 1 volley). */
    public static int PICKUP_BALLS = 4;

    /** After the alliance tips A (B up again), wait this long before driving back to shoot, ms. */
    public static double ALLIANCE_SETTLE_MS = 3000;

    /** Auto time, s, after which the pickup no longer starts (park instead); the tip watch is cut short to end by it. */
    public static double PICKUP_CUTOFF_S = 18;

    /**
     * Auto time, s, by which the alliance tip must be seen to still settle, drive back and shoot (about 3 s settle,
     * 3 s drive, 1.5 s volley). Later = park. 2026-12-03: 22 (was 19, which also left time for the whole park; the
     * first run reached it right as the pickup ended). The park after the shot may be cut off by the end of auto.
     */
    public static double SHOOT_CUTOFF_S = 22;

    /** Auto time, s, after which no further floor scan starts (second spot, under the hive). */
    public static double MORE_SCANS_CUTOFF_S = 20;

    private final QualityControlVisionRoute route;

    protected MainAutoQualityControlVision(Robot robot, Alliance alliance, QualityControlVisionRoute route) {
        super(robot, alliance, StartPose.of(route));
        this.route = route;
    }

    @Override
    protected Command routine() {
        final long[] startNs = {0};
        // The hive has read B up since the start check: needed before an A up counts as our tip.
        final boolean[] sawBUp = {false};
        final boolean[] ourTip = {false};
        final boolean[] allianceTip = {false};
        // Balls the pickups so far planned to take (FloorCommands.lastCovered after each).
        final int[] taken = {0};

        // Runs alongside Quality Control: B up is remembered even if it is only seen mid-volley or mid-drive.
        Command watchForB = Command.build()
                .setExecute(() -> noteBUp(sawBUp))
                .setDone(() -> false);

        Command qualityControl = sequential(
                step("check-tip-b", TipCommands.waitUntilTippedThen(robot.hive(),
                        MainAutoQualityControl.TIP_WAIT_MS,
                        Commands.waitMs(MainAutoQualityControl.TIP_SETTLE_MS), Commands.instant(() -> { }))),
                step("preload-volley", ShootCommands.preloadVolley(robot)),
                // The arm deploys once the path is DEPLOY_AT_DONE done; if the path ends sooner (stuck), right after.
                step("flowerintake", deadline(
                        AutoCommands.driveIntakingUnjam(robot, route.flowerintake(),
                                MainAutoQualityControl.FLOWER_SPEED_PERCENT),
                        Commands.waitUntil(() -> robot.follower().completion()
                                        >= MainAutoQualityControl.DEPLOY_AT_DONE)
                                .then(Commands.instant(robot.flower::deploy)))
                        .then(Commands.instant(robot.flower::deploy))),
                step("flower1-intake", AutoCommands.intakeFor(robot, MainAutoQualityControl.INTAKE_AFTER_MS)),
                step("flower1backout", parallel(
                        AutoCommands.drive(robot, route.flower1backout()),
                        Commands.waitMs(MainAutoQualityControl.STOW_AFTER_MS)
                                .then(Commands.instant(robot.flower::stow)))),
                step("flower1-volley", ShootCommands.volley(robot)),
                step("tovision", AutoCommands.drive(robot, route.tovision())),
                // Our tip: B was up, and now A is (state() is the latched last decision, so this A came after it).
                step("watch-tip", Commands.lazy(() -> Commands.waitUntil(() -> {
                    noteBUp(sawBUp);
                    ourTip[0] = sawBUp[0] && robot.hive().state() == HiveState.A_UP;
                    return ourTip[0];
                }).raceWith(Commands.waitMs(Math.max(0, Math.min(TIP_WATCH_MS,
                        (PICKUP_CUTOFF_S - elapsedS(startNs[0])) * 1000)))))));

        Command shootAndPark = sequential(
                step("alliance-settle", Commands.waitMs(ALLIANCE_SETTLE_MS)),
                // From wherever the pickup ended, around the hive rails and flower 1 (under the hive allowed).
                step("toshoot", FloorCommands.driveAround(robot, StartPose.of(route))),
                step("start-volley", ShootCommands.volley(robot)),
                step("parkfromstart", AutoCommands.drive(robot, route.parkfromstart())));

        Command afterPickup = sequential(
                // The alliance tip: B up again (latched last decision, so decided after our A up). Too late = park.
                step("watch-alliance-tip", Commands.waitUntil(() -> {
                    boolean inTime = elapsedS(startNs[0]) < SHOOT_CUTOFF_S;
                    if (robot.hive().state() == HiveState.B_UP) {
                        allianceTip[0] = inTime;
                        return true;
                    }
                    return !inTime;
                })),
                Commands.conditional(() -> allianceTip[0],
                        shootAndPark,
                        step("parknotip", FloorCommands.driveAround(robot, route.parkPose()))));

        Command underHive = sequential(
                step("tounderhive", FloorCommands.driveAround(robot, route.scan2UnderHivePose())),
                step("pickup3", Commands.lazy(() -> FloorCommands.pickUp(robot, PICKUP_BALLS - taken[0]))),
                Commands.instant(() -> taken[0] += FloorCommands.lastCovered().size()));

        Command secondSpot = sequential(
                step("toscan2", FloorCommands.driveAround(robot, route.scan2Pose())),
                step("pickup2", Commands.lazy(() -> FloorCommands.pickUp(robot, PICKUP_BALLS - taken[0]))),
                Commands.instant(() -> taken[0] += FloorCommands.lastCovered().size()),
                Commands.conditional(() -> moreToScan(taken[0], startNs[0]), underHive,
                        Commands.instant(() -> { })));

        Command corner = sequential(
                step("tocorner", FloorCommands.driveAround(robot, route.cornerLookPose())),
                step("pickupcorner", Commands.lazy(() -> FloorCommands.pickUp(robot, PICKUP_BALLS - taken[0]))),
                Commands.instant(() -> taken[0] += FloorCommands.lastCovered().size()),
                Commands.conditional(() -> moreToScan(taken[0], startNs[0]), secondSpot,
                        Commands.instant(() -> { })));

        Command vision = sequential(
                step("ball-settle", Commands.waitMs(BALL_SETTLE_MS)),
                step("pickup", FloorCommands.pickUp(robot, PICKUP_BALLS)),
                Commands.instant(() -> taken[0] = FloorCommands.lastCovered().size()),
                Commands.conditional(() -> moreToScan(taken[0], startNs[0]), corner,
                        Commands.instant(() -> { })),
                // Nothing planned anywhere = nothing to shoot: park.
                Commands.conditional(() -> taken[0] == 0,
                        step("parkempty", FloorCommands.driveAround(robot, route.parkPose())),
                        afterPickup));

        return sequential(
                Commands.instant(() -> {
                    startNs[0] = System.nanoTime();
                    sawBUp[0] = false;
                    ourTip[0] = false;
                    allianceTip[0] = false;
                    taken[0] = 0;
                }),
                deadline(qualityControl, watchForB),
                Commands.conditional(() -> ourTip[0] && elapsedS(startNs[0]) < PICKUP_CUTOFF_S,
                        vision,
                        step("park", AutoCommands.drive(robot, route.park()))),
                StepMarks.routineEnd());
    }

    private void noteBUp(boolean[] sawBUp) {
        if (robot.hive().state() == HiveState.B_UP) {
            sawBUp[0] = true;
        }
    }

    /** Room for more balls and time for another scan. */
    private static boolean moreToScan(int taken, long startNs) {
        return taken < PICKUP_BALLS && elapsedS(startNs) < MORE_SCANS_CUTOFF_S;
    }

    /** Seconds since startNs (System.nanoTime). */
    private static double elapsedS(long startNs) {
        return (System.nanoTime() - startNs) / 1e9;
    }
}
