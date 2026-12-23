package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Velocity;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/** Mecanum with max power + max speed for path following. */
public class LimitedMecanum extends Mecanum {

    /** Max wheel power while following, 0-1. Also max speed = this x full speed. Manual drive ignore it. */
    public static double maxPower = 1.0;

    /**
     * Over the speed limit, the share of the drive power given to braking per in/s over, 0-1. The rest stays on the
     * path, so the robot keeps steering while it slows. 2026-12-03: braking used to replace the path power outright,
     * so the robot flipped between full brake and full drive every loop at the limit (jitter on slowed paths).
     */
    public static double BRAKE_KP = 0.05;

    /** Field velocity + heading. Robot set after follower made. Null = no speed limit. */
    public static Supplier<Velocity> velocity;
    public static DoubleSupplier heading;

    /**
     * True = the pose is stale (the OctoQuad stopped answering): path following writes zero power instead of chasing a
     * frozen pose off across the field. Manual drive is not stopped. Null = never.
     */
    public static BooleanSupplier poseLost;

    public LimitedMecanum(HardwareMap map, MecanumConfig config) {
        super(map, config);
    }

    @Override
    public void drive(DrivePowers powers, boolean manual) {
        if (!manual && poseLost != null && poseLost.getAsBoolean()) {
            super.drive(new DrivePowers(0, 0, 0), manual);
            return;
        }
        if (!manual && maxPower < 1.0) {
            double biggest = 1.0;
            for (double wheel : computeWheelPowersUnnormalized(powers)) {
                biggest = Math.max(biggest, Math.abs(wheel));
            }
            double scale = maxPower / biggest;
            powers = new DrivePowers(
                    powers.forward() * scale, powers.strafe() * scale, powers.turn() * scale);
            Velocity v = velocity == null || heading == null ? null : velocity.get();
            if (v != null) {
                double limit = maxPower * Constants.foresightConfig.maxAchievableForwardVelocity.get();
                powers = blendBrake(powers, v.vx, v.vy, heading.getAsDouble(), limit);
            }
        }
        super.drive(powers, manual);
    }

    /**
     * Path powers with braking mixed in when the field velocity (vx, vy) is over limit (in/s): the brake share grows
     * BRAKE_KP per in/s over, the path keeps the rest. At or under the limit the powers come back unchanged. Turn is
     * never touched. Robot frame out, like the input.
     */
    static DrivePowers blendBrake(DrivePowers powers, double vx, double vy, double headingRad, double limit) {
        double speed = Math.hypot(vx, vy);
        if (speed <= limit || speed < 1e-6) {
            return powers;
        }
        double brake = Math.min(1.0, BRAKE_KP * (speed - limit));
        double forwardV = vx * Math.cos(headingRad) + vy * Math.sin(headingRad);
        double strafeV = -vx * Math.sin(headingRad) + vy * Math.cos(headingRad);
        double keep = 1 - brake;
        return new DrivePowers(
                powers.forward() * keep - forwardV / speed * brake,
                powers.strafe() * keep - strafeV / speed * brake,
                powers.turn());
    }
}
