package org.firstinspires.ftc.teamcode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNotSame;

import org.firstinspires.ftc.teamcode.vision.FakeHiveWatcher;
import org.firstinspires.ftc.teamcode.vision.HiveState;
import org.junit.Test;

public class RobotHiveTest {

    @Test
    public void noCameraUntilAnAutoOpensOne() {
        Robot robot = new Robot();
        assertNotNull(robot.hive());
        assertEquals(HiveState.UNKNOWN, robot.hive().state());
    }

    @Test
    public void useHiveClosesTheOldWatcher() {
        Robot robot = new Robot();
        FakeHiveWatcher first = new FakeHiveWatcher();
        robot.useHive(first);
        robot.useHive(new FakeHiveWatcher());
        assertEquals(1, first.closes);
    }

    @Test
    public void theEndOfTheOpModeClosesTheCamera() {
        Robot robot = new Robot();
        FakeHiveWatcher camera = new FakeHiveWatcher();
        robot.useHive(camera);
        robot.initCheck().afterEnd();
        assertEquals(1, camera.closes);
        assertNotSame(camera, robot.hive());
        assertEquals(HiveState.UNKNOWN, robot.hive().state());
    }
}
