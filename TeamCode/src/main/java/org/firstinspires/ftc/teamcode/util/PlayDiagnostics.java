package org.firstinspires.ftc.teamcode.util;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Switches for finding which part of the PLAY loop makes the OctoQuad reads fail. All true = normal robot. Set one to
 * false in Panels, INIT, PLAY, and watch the bad reads; the OctoQuad is still read every loop whatever is switched off.
 *   DRIVE         false = no follower.update(): no drive motor writes, only the OctoQuad read (pose stops updating)
 *   MECHANISMS    false = no mechanism periodic or default commands: no flywheel, turret, hood, flower, intake writes
 *   MOTOR_LOOP    false = the NextFTC motor event loop is emptied every loop: no NextMotor updates reach the hub
 *   BATTERY       false = no battery voltage reads
 *   SHOT_SOLVER   false = no shot solve each loop
 */
@Configurable
public final class PlayDiagnostics {

    public static boolean DRIVE = true;
    public static boolean MECHANISMS = true;
    public static boolean MOTOR_LOOP = true;
    public static boolean BATTERY = true;
    public static boolean SHOT_SOLVER = true;

    private PlayDiagnostics() {
    }
}
