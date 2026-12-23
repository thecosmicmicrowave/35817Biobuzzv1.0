package org.firstinspires.ftc.teamcode.commands;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** ShootCommands.isStill: the speed and turn limits auto volleys wait for. */
public class StillTest {

    @Test
    public void stillMeansSlowAndBarelyTurning() {
        assertTrue(ShootCommands.isStill(1, 1, Math.toRadians(5)));
        assertFalse(ShootCommands.isStill(3, 0, 0));
        assertFalse(ShootCommands.isStill(0, 0, Math.toRadians(20)));
        assertFalse(ShootCommands.isStill(0, 0, Math.toRadians(-20)));
    }
}
