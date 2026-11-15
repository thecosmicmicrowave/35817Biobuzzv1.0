package org.firstinspires.ftc.teamcode.vision;

/** Something that knows which hive cell is up: the turret camera on the robot, a fake in the sim and tests. */
public interface HiveWatcher {

    /** The current judgement; UNKNOWN when unsure or without a camera. */
    HiveState state();

    /** Once per loop: take in the newest camera frame. */
    void update();

    /** Release the camera. Safe to call twice. */
    void close();

    /** Why there is no judgement ("" when the camera is running). */
    String problem();

    /** A watcher with no camera: always UNKNOWN, with the reason shown on telemetry. */
    static HiveWatcher missing(String reason) {
        return new HiveWatcher() {
            @Override
            public HiveState state() {
                return HiveState.UNKNOWN;
            }

            @Override
            public void update() {
            }

            @Override
            public void close() {
            }

            @Override
            public String problem() {
                return reason;
            }
        };
    }
}
