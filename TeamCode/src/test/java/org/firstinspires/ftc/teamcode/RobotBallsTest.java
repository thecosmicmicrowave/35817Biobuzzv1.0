package org.firstinspires.ftc.teamcode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotSame;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.vision.FakeBallFinder;
import org.firstinspires.ftc.teamcode.vision.FakeHiveWatcher;
import org.junit.Test;

public class RobotBallsTest {

    @Test
    public void noLimelightUntilAnAutoOpensOne() {
        Robot robot = new Robot();
        assertTrue(robot.balls().look(new Pose(0, 0, 0)).isEmpty());
    }

    @Test
    public void useBallsClosesTheOldFinder() {
        Robot robot = new Robot();
        FakeBallFinder first = new FakeBallFinder();
        robot.useBalls(first);
        robot.useBalls(new FakeBallFinder());
        assertEquals(1, first.closes);
    }

    @Test
    public void theEndOfTheOpModeClosesTheLimelight() {
        Robot robot = new Robot();
        FakeBallFinder limelight = new FakeBallFinder();
        robot.useBalls(limelight);
        robot.initCheck().afterEnd();
        assertEquals(1, limelight.closes);
        assertNotSame(limelight, robot.balls());
    }

    @Test
    public void aFinderThatThrowsOnCloseIsStillResetAtTheEnd() {
        Robot robot = new Robot();
        FakeBallFinder limelight = new FakeBallFinder();
        limelight.throwOnClose = true;
        robot.useBalls(limelight);
        try {
            robot.initCheck().afterEnd();
            fail("the close failure should propagate");
        } catch (IllegalStateException expected) {
            // fine: the reset below must still have happened
        }
        assertNotSame(limelight, robot.balls());
        assertTrue(robot.balls().look(new Pose(0, 0, 0)).isEmpty());
    }

    @Test
    public void aHiveThatThrowsOnCloseStillClosesTheLimelight() {
        Robot robot = new Robot();
        FakeBallFinder limelight = new FakeBallFinder();
        robot.useBalls(limelight);
        robot.useHive(new FakeHiveWatcher() {
            @Override
            public void close() {
                throw new IllegalStateException("hive close failed");
            }
        });
        try {
            robot.initCheck().afterEnd();
            fail("the close failure should propagate");
        } catch (IllegalStateException expected) {
            // fine
        }
        assertEquals(1, limelight.closes);
        assertNotSame(limelight, robot.balls());
    }

    @Test
    public void useBallsNullMeansNoLimelight() {
        Robot robot = new Robot();
        robot.useBalls(null);
        assertTrue(robot.balls().look(new Pose(0, 0, 0)).isEmpty());
    }
}
