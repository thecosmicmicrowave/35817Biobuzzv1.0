package org.firstinspires.ftc.teamcode;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.field.HiveCell;
import org.firstinspires.ftc.teamcode.intake.FlowerArm;
import org.firstinspires.ftc.teamcode.intake.Intake;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.LimitedMecanum;
import org.firstinspires.ftc.teamcode.pedro.SharedOctoQuadLocalizer;
import org.firstinspires.ftc.teamcode.shooter.Flywheel;
import org.firstinspires.ftc.teamcode.shooter.Hood;
import org.firstinspires.ftc.teamcode.shooter.ShotSolution;
import org.firstinspires.ftc.teamcode.shooter.ShotSolver;
import org.firstinspires.ftc.teamcode.shooter.ShotTable;
import org.firstinspires.ftc.teamcode.shooter.Turret;
import org.firstinspires.ftc.teamcode.util.Battery;
import org.firstinspires.ftc.teamcode.util.OdometryDebugLog;
import org.firstinspires.ftc.teamcode.vision.BallFinder;
import org.firstinspires.ftc.teamcode.vision.HiveWatcher;

import java.util.Arrays;
import java.util.Collections;
import java.util.HashSet;
import java.util.Set;

import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.robot.NextRobot;
import dev.nextftc.robot.opmode.OpModeHook;

/**
 * The whole robot. NextFTC creates one instance for the app session; each OpMode calls bindHardware()
 * and initFollower() (or beginAuto()) in its constructor, and passes initCheck() as a hook.
 *
 * Loop order (NextFTC): OpMode periodic (gamepads, drive powers) -> Robot.periodic (one OctoQuad read,
 * battery, one ShotSolution) -> mechanism periodic (motor/servo writes) -> command scheduler -> telemetry.
 */
public class Robot implements NextRobot {

    public final Battery battery = new Battery();
    public final Flywheel flywheel = new Flywheel(battery);
    public final Turret turret = new Turret();
    public final Hood hood = new Hood();
    public final Intake intake = new Intake();
    public final FlowerArm flower = new FlowerArm();

    private final ShotSolver solver = new ShotSolver(ShotTable::flightTimeS);
    private final Set<Mechanism> mechanisms = Collections.unmodifiableSet(
            new HashSet<Mechanism>(Arrays.asList(flywheel, turret, hood, intake, flower)));

    private Follower follower;
    private SharedOctoQuadLocalizer localizer;
    private Alliance alliance = Alliance.BLUE;
    private HiveCell cell = HiveCell.A;
    private int restartSlot = 0;
    private final AutoHandoff handoff = new AutoHandoff();
    private long lastSolveNanos = 0;
    private OdometryDebugLog odoLog;
    private static final String NO_CAMERA = "no camera opened (autos open it)";
    /** The turret camera's hive judgement; a no-camera watcher until an auto opens the camera. */
    private HiveWatcher hive = HiveWatcher.missing(NO_CAMERA);
    private static final String NO_LIMELIGHT = "no Limelight opened (autos open it)";
    /** Floor pollen finder; a no-camera finder until an auto opens the Limelight. */
    private BallFinder balls = BallFinder.missing(NO_LIMELIGHT);

    /**
     * The first INIT error of this OpMode, thrown by initCheck() once the constructor is done. NextFTC builds the
     * OpMode by reflection, so an exception thrown in its constructor arrives wrapped in an InvocationTargetException,
     * which the SDK does not catch: the Driver Station never shows its message (the RC app may even restart).
     */
    private RuntimeException initError;
    private final OpModeHook initCheck = new OpModeHook() {
        @Override
        public void afterConstruction() {
            if (initError != null) {
                throw initError;
            }
        }

        @Override
        public void afterEnd() {
            try {
                hive.close();
            } finally {
                hive = HiveWatcher.missing(NO_CAMERA);
                try {
                    balls.close();
                } finally {
                    balls = BallFinder.missing(NO_LIMELIGHT);
                    if (odoLog != null) {
                        odoLog.close();
                    }
                }
            }
        }
    };


    /**
     * Fresh servo objects and the battery sensor. Call first in every OpMode constructor. Motors are made once for the
     * app session, as in v1.0: rebuilding them each OpMode sent their first-use setup to the hub at every PLAY, which
     * lined up with the OctoQuad read bursts. After a Driver Station "Restart Robot" or a config activation, power-cycle
     * the robot so the motors are not left on the closed hardware map.
     */
    public void bindHardware(HardwareMap hardwareMap) {
        initError = null;
        if (odoLog != null) {
            odoLog.close();
        }
        odoLog = new OdometryDebugLog();
        turret.bindServos();
        hood.bindServos();
        flower.bindServos();
        battery.bind(hardwareMap);
    }

    /**
     * Pass as an OpMode hook: super(robot, BulkReadHook.INSTANCE, robot.initCheck()). NextFTC calls its
     * afterConstruction() directly, so an INIT error kept by initFollower or resetInInit reaches the SDK as itself and
     * the Driver Station shows its message.
     */
    public OpModeHook initCheck() {
        return initCheck;
    }

    /**
     * Build the follower at a start pose. The follower is required: a missing OctoQuad (or one that never reports
     * RUNNING) fails here, and the error is kept for initCheck() instead of thrown inside the OpMode constructor.
     */
    public void initFollower(HardwareMap hardwareMap, Pose startPose) {
        handoff.stopRecording();
        try {
            buildFollower(hardwareMap, startPose);
        } catch (RuntimeException e) {
            initError = e;
        }
    }

    /** Package-private so a test can build a Robot without hardware. */
    void buildFollower(HardwareMap hardwareMap, Pose startPose) {
        LimitedMecanum.maxPower = 1.0;
        localizer = null;
        localizer = new SharedOctoQuadLocalizer(hardwareMap, Constants.localizerConfig);
        follower = Constants.create(hardwareMap, localizer);
        flywheel.useOctoQuad(localizer);
        follower.setPose(startPose);
        LimitedMecanum.velocity = follower::velocity;
        LimitedMecanum.heading = () -> follower.pose().heading();
        SharedOctoQuadLocalizer built = localizer;
        LimitedMecanum.poseLost = built::lost;
        solver.reset();
        solver.setShootOnMove(true);
        lastSolveNanos = 0;
    }

    /** Auto start: alliance, cell A (starts up), follower at the start pose; teleop will continue from here. */
    public void beginAuto(HardwareMap hardwareMap, Alliance autoAlliance, Pose startPose) {
        alliance = autoAlliance;
        cell = HiveCell.A;
        handoff.clear();
        initFollower(hardwareMap, startPose);
        solver.setShootOnMove(false); // auto shoots standing still: no lead
        if (initError == null) {
            handoff.beginAuto(startPose);
        }
    }

    /** An auto ran and no teleop loop has used its end pose yet. */
    public boolean hasAutoHandoff() {
        return handoff.pending();
    }

    /** Teleop start pose: where auto ended, else slot 0 for the alliance. Read at INIT; does not use it up. */
    public Pose handoffPose() {
        return handoff.poseOr(Field.startPose(alliance));
    }

    /**
     * Teleop's first loop: the auto pose is used up. Not in start(): NextFTC also calls start() after a STOP during
     * INIT, and that teleop never ran.
     */
    public void clearAutoHandoff() {
        handoff.clear();
    }

    /** Which hive cell the camera sees up. Never null. */
    public HiveWatcher hive() {
        return hive;
    }

    /** Use this watcher from now on; the previous one is closed. */
    public void useHive(HiveWatcher watcher) {
        hive.close();
        hive = watcher;
    }

    /** Sees pollen on the floor. Never null. */
    public BallFinder balls() {
        return balls;
    }

    /** Use this finder from now on; the previous one is closed. */
    public void useBalls(BallFinder finder) {
        balls.close();
        balls = finder != null ? finder : BallFinder.missing(NO_LIMELIGHT);
    }

    /** reset() from an OpMode constructor: skipped after an earlier INIT error, and its own error kept for initCheck(). */
    public void resetInInit() {
        if (initError != null) {
            return;
        }
        try {
            reset();
        } catch (RuntimeException e) {
            initError = e;
        }
    }

    /** Every mechanism to a known state. */
    public void reset() {
        flywheel.reset();
        turret.reset();
        hood.reset();
        intake.reset();
        flower.reset();
    }


    @Override
    public void periodic() {
        follower.update();
        handoff.record(follower.pose());
        battery.update();
        hive.update();
        solveShot();
        if (odoLog != null) {
            odoLog.log(this, "ACTIVE");
        }
    }

    /** Init loop: mechanism periodic does not run before start, so point the turret here. */
    public void aimInInit() {
        solveShot();
        turret.applyTrackingNow();
        if (odoLog != null) {
            odoLog.log(this, "INIT");
        }
    }

    /** Log an INIT sample with an optional note (e.g. from disabledPeriodic). */
    public void logInit(String note) {
        if (odoLog != null) {
            odoLog.log(this, "INIT", note);
        }
    }

    /** The odometry debug logger recording to FIRST/odometry-latest.csv. */
    public OdometryDebugLog odoLog() {
        return odoLog;
    }

    private void solveShot() {
        long now = System.nanoTime();
        double dt = lastSolveNanos == 0 ? 0 : Math.min((now - lastSolveNanos) / 1e9, 0.1);
        lastSolveNanos = now;
        Pose pose = follower.pose();
        Velocity velocity = follower.velocity();
        double vx = velocity == null ? 0 : velocity.vx;
        double vy = velocity == null ? 0 : velocity.vy;
        double omega = velocity == null ? 0 : velocity.omega;
        ShotSolution shot = solver.update(pose.x(), pose.y(), pose.heading(), vx, vy, omega, dt,
                Field.aimX(alliance, cell), Field.aimY(alliance, cell),
                Field.cellX(alliance, cell), Field.cellY(alliance, cell));
        turret.setTracking(shot.turretDeg, shot.turretRateDegPerS);
        hood.setTracking(ShotTable.hood(shot.distanceIn));
        flywheel.setTrackingRpm(ShotTable.rpm(shot.distanceIn));
    }

    @Override
    public Set<Mechanism> getMechanisms() {
        return mechanisms;
    }

    /** The shot computed this loop. */
    public ShotSolution shot() {
        return solver.solution();
    }

    public boolean readyToShoot() {
        return flywheel.atSpeed() && aimSettled();
    }

    /** Turret and hood where the shot wants them. */
    public boolean aimSettled() {
        return turret.settled() && hood.settled();
    }


    /** This OpMode's OctoQuad localizer (null if INIT failed). For tests that read it directly. */
    public SharedOctoQuadLocalizer localizer() {
        return localizer;
    }

    public Follower follower() {
        return follower;
    }

    public Pose pose() {
        return follower.pose();
    }

    public Velocity velocity() {
        Velocity velocity = follower.velocity();
        return velocity == null ? Velocity.zero() : velocity;
    }

    public void driveRobotCentric(double forward, double strafe, double turn) {
        follower.manual(new DrivePowers(forward, strafe, turn));
    }


    public Alliance alliance() {
        return alliance;
    }

    public void setAlliance(Alliance newAlliance) {
        alliance = newAlliance;
    }

    public HiveCell cell() {
        return cell;
    }

    public void setCell(HiveCell newCell) {
        cell = newCell;
    }

    /** Aim at the cell on the robot's side of the hive (teleop, and auto until spec 2). */
    public void pickCellBySide() {
        cell = Field.cellOnSide(alliance, follower.pose().y(), cell);
    }

    public int restartSlot() {
        return restartSlot;
    }

    public void setRestartSlot(int slot) {
        restartSlot = Math.floorMod(slot, Field.RESTART_SLOTS);
    }

    /** Pose = that restart slot for this alliance, and hold there. */
    public void resetPoseToSlot(int slot) {
        setRestartSlot(slot);
        Pose pose = Field.restartPose(alliance, restartSlot);
        follower.setPose(pose);
        follower.hold(pose);
        solver.reset();
    }

    /** Keep y, set x to xIn and the heading to headingRad (field frame): fixes drifted odometry in teleop. */
    public void resetXAndHeading(double xIn, double headingRad) {
        Pose now = follower.pose();
        Pose reset = new Pose(xIn, now.y(), headingRad);
        follower.setPose(reset);
        if (follower.holding()) {
            follower.hold(reset); // the old hold target is the old pose: the robot would drive and turn back to it
        }
        solver.reset();
    }

    /** Keep x, set y and the heading from Field.wallResetPose: front bumper flush on the left or right wall. */
    public void resetOnWall(boolean leftWall) {
        Pose wall = Field.wallResetPose(alliance, leftWall);
        Pose reset = new Pose(follower.pose().x(), wall.y(), wall.heading());
        follower.setPose(reset);
        if (follower.holding()) {
            follower.hold(reset); // the old hold target is the old pose: the robot would drive and turn back to it
        }
        solver.reset();
    }

    public void resetPoseToStart() {
        resetPoseToSlot(restartSlot);
    }
}
