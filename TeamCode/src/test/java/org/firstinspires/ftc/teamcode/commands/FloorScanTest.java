package org.firstinspires.ftc.teamcode.commands;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.field.FieldObstacles;
import org.firstinspires.ftc.teamcode.vision.BallPicker;
import org.firstinspires.ftc.teamcode.vision.FakeBallFinder;
import org.firstinspires.ftc.teamcode.vision.FloorBall;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.List;

public class FloorScanTest {

    private static final double EPS = 1e-6;
    private double savedDeg;
    private double savedMerge;
    private double savedRightDeg;
    private double[] savedFrame;
    private double[] savedObstacles;

    @Before
    public void setUp() {
        savedDeg = FloorCommands.SCAN_LEFT_DEG;
        savedRightDeg = FloorCommands.SCAN_RIGHT_DEG;
        savedMerge = FloorCommands.SCAN_MERGE_IN;
        FloorCommands.SCAN_LEFT_DEG = 20;
        FloorCommands.SCAN_RIGHT_DEG = 20;
        FloorCommands.SCAN_MERGE_IN = 4;
        savedFrame = new double[] {Field.FRAME_MIN_X, Field.FRAME_MAX_X, Field.FRAME_MIN_Y, Field.FRAME_MAX_Y};
        Field.FRAME_MIN_X = 52.5 - (144 - Field.SIZE_IN) / 2;
        Field.FRAME_MAX_X = 91.5 - (144 - Field.SIZE_IN) / 2;
        Field.FRAME_MIN_Y = 47.3 - (144 - Field.SIZE_IN) / 2;
        Field.FRAME_MAX_Y = 96.7 - (144 - Field.SIZE_IN) / 2;
        savedObstacles = FieldObstacles.openFloor(); // open floor; obstacle tests put the real ones back
    }

    @After
    public void tearDown() {
        FloorCommands.SCAN_LEFT_DEG = savedDeg;
        FloorCommands.SCAN_RIGHT_DEG = savedRightDeg;
        FloorCommands.SCAN_MERGE_IN = savedMerge;
        Field.FRAME_MIN_X = savedFrame[0];
        Field.FRAME_MAX_X = savedFrame[1];
        Field.FRAME_MIN_Y = savedFrame[2];
        Field.FRAME_MAX_Y = savedFrame[3];
        FieldObstacles.restore(savedObstacles);
    }

    private static Pose at(double x, double y, double deg) {
        return new Pose(x, y, Math.toRadians(deg));
    }

    private static FakeBallFinder finder(double... xy) {
        FakeBallFinder f = new FakeBallFinder();
        for (int i = 0; i < xy.length; i += 2) {
            f.balls.add(new FloorBall(xy[i], xy[i + 1]));
        }
        return f;
    }

    @Test
    public void theSameBallSeenFromTwoHeadingsIsOneBallKeptFromTheMoreCentredLook() {
        FloorScan scan = new FloorScan(at(110, 30, 90));
        // 11 deg off centre from the first look.
        scan.look(at(110, 30, 90), finder(115, 55));
        // The same ball from 20 deg left, measured 1 in away: 33 deg off centre there.
        scan.look(at(110, 30, 110), finder(115.8, 55.6, 96, 52));
        List<FloorBall> balls = scan.balls();
        assertEquals(2, balls.size());
        assertEquals(115, balls.get(0).x, EPS);
        assertEquals(55, balls.get(0).y, EPS);
        assertEquals(2, scan.looks());
    }

    @Test
    public void aMoreCentredRepeatReplacesTheEarlierPosition() {
        FloorScan scan = new FloorScan(at(110, 30, 90));
        scan.look(at(110, 30, 90), finder(98, 52));
        scan.look(at(110, 30, 110), finder(98.5, 52.5));
        assertEquals(1, scan.balls().size());
        assertEquals(98.5, scan.balls().get(0).x, EPS);
    }

    @Test
    public void twoBallsInOneLookStayTwoEvenWhenClose() {
        FloorScan scan = new FloorScan(at(110, 30, 90));
        scan.look(at(110, 30, 90), finder(110, 50, 113, 50));
        assertEquals(2, scan.balls().size());
        // ...and a third 5 in away in another look is a different ball.
        scan.look(at(110, 30, 110), finder(105, 50));
        assertEquals(3, scan.balls().size());
    }

    @Test
    public void enoughBallsAtTheStartHeadingMeansNoTurns() {
        FloorScan scan = new FloorScan(at(110, 30, 90));
        scan.look(at(110, 30, 90), finder(110, 50, 114, 60, 108, 70, 112, 80));
        assertTrue(Double.isNaN(scan.next(Alliance.BLUE, 4)));
        assertFalse(scan.turned());
        assertEquals(1, scan.looks());
    }

    @Test
    public void theScanStopsOnceItHasEnough() {
        FloorScan scan = new FloorScan(at(110, 30, 90));
        scan.look(at(110, 30, 90), finder(110, 50, 114, 60));
        assertEquals(Math.toRadians(110), scan.next(Alliance.BLUE, 4), EPS);
        scan.look(at(110, 30, 110), finder(100, 50, 98, 60));
        // Four now: the right side is not looked at, but the robot is turned and must come back.
        assertTrue(Double.isNaN(scan.next(Alliance.BLUE, 4)));
        assertTrue(scan.turned());
        assertEquals(Math.toRadians(90), scan.home().heading(), EPS);
        assertEquals(110, scan.home().x(), EPS);
    }

    @Test
    public void theSweepCountsTheBallsItIsGivenTowardEnough() {
        FloorScan scan = new FloorScan(at(110, 30, 90));
        List<FloorBall> two = java.util.Arrays.asList(new FloorBall(110, 50), new FloorBall(114, 60));
        assertEquals(Math.toRadians(110), scan.next(Alliance.BLUE, 4, two), EPS);
        assertEquals(1, scan.sides());
        List<FloorBall> four = new java.util.ArrayList<>(two);
        four.add(new FloorBall(100, 50));
        four.add(new FloorBall(98, 60));
        assertTrue(Double.isNaN(scan.next(Alliance.BLUE, 4, four)));
        assertTrue(scan.turned());
        assertTrue(scan.enough(Alliance.BLUE, 4, four));
        assertFalse(scan.enough(Alliance.BLUE, 4, two));
    }

    @Test
    public void ballsOnTheOtherHalfDoNotCountTowardEnough() {
        FloorScan scan = new FloorScan(at(80, 30, 90));
        scan.look(at(80, 30, 90), finder(60, 50, 65, 60, 62, 70, 85, 80));
        assertEquals(Math.toRadians(110), scan.next(Alliance.BLUE, 4), EPS);
    }

    @Test
    public void bothSidesAreLookedAtWhenThereAreTooFew() {
        FloorScan scan = new FloorScan(at(110, 30, 90));
        scan.look(at(110, 30, 90), finder(110, 50));
        assertEquals(Math.toRadians(110), scan.next(Alliance.BLUE, 4), EPS);
        scan.look(at(110, 30, 110), finder());
        assertEquals(Math.toRadians(70), scan.next(Alliance.BLUE, 4), EPS);
        scan.look(at(110, 30, 70), finder());
        assertTrue(Double.isNaN(scan.next(Alliance.BLUE, 4)));
        assertEquals(3, scan.looks());
    }

    @Test
    public void anUnsafeSideIsSkipped() {
        // Facing +x 11.4 in above the bottom wall: turning left 20 deg keeps the back-right corner 1.48 in off the
        // wall (margin 1), turning right 20 deg brings the front-right corner to 0.51 in, inside the margin.
        FloorScan low = new FloorScan(at(110, 11.4, 0));
        assertTrue(BallPicker.turnClear(110, 11.4, 0, Math.toRadians(20)));
        assertFalse(BallPicker.turnClear(110, 11.4, Math.toRadians(20), Math.toRadians(-20)));
        low.look(at(110, 11.4, 0), finder());
        assertEquals(Math.toRadians(20), low.next(Alliance.BLUE, 4), EPS);
        low.look(at(110, 11.4, 20), finder());
        assertTrue(Double.isNaN(low.next(Alliance.BLUE, 4)));
        assertEquals(2, low.looks());
        // The mirror image against the top wall: the left turn is the unsafe one, so it goes straight to the right.
        FloorScan high = new FloorScan(at(110, Field.SIZE_IN - 11.4, 0));
        high.look(at(110, Field.SIZE_IN - 11.4, 0), finder());
        assertEquals(Math.toRadians(-20), high.next(Alliance.BLUE, 4), EPS);
    }

    @Test
    public void aLookSpreadOverPollsMergesTheSameAsABlockingOne() {
        FloorScan blocking = new FloorScan(at(110, 30, 90));
        blocking.look(at(110, 30, 90), finder(115, 55));
        blocking.look(at(110, 30, 110), finder(115.8, 55.6, 96, 52));

        FloorScan spread = new FloorScan(at(110, 30, 90));
        FakeBallFinder first = finder(115, 55);
        first.pollsPerLook = 3;
        spread.startLook(at(110, 30, 90), first);
        assertFalse(spread.pollLook());
        assertFalse(spread.pollLook());
        assertTrue(spread.pollLook());
        assertTrue(spread.pollLook());
        FakeBallFinder second = finder(115.8, 55.6, 96, 52);
        second.pollsPerLook = 2;
        spread.startLook(at(110, 30, 110), second);
        assertFalse(spread.pollLook());
        assertTrue(spread.pollLook());

        assertEquals(blocking.looks(), spread.looks());
        assertEquals(blocking.balls().size(), spread.balls().size());
        for (int i = 0; i < blocking.balls().size(); i++) {
            assertEquals(blocking.balls().get(i).x, spread.balls().get(i).x, EPS);
            assertEquals(blocking.balls().get(i).y, spread.balls().get(i).y, EPS);
        }
    }

    @Test
    public void aSpreadLookThatThrowsIsDoneAndKeepsTheOtherBalls() {
        FloorScan scan = new FloorScan(at(110, 30, 90));
        scan.startLook(at(110, 30, 90), finder(110, 50));
        assertTrue(scan.pollLook());
        FakeBallFinder bad = finder(120, 60);
        bad.throwOnLook = true;
        bad.pollsPerLook = 2;
        scan.startLook(at(110, 30, 110), bad);
        assertFalse(scan.pollLook());
        assertTrue(scan.pollLook());
        assertEquals(1, scan.balls().size());
        assertEquals(2, scan.looks());
    }

    @Test
    public void aLookThatThrowsKeepsTheOtherLooksBalls() {
        FloorScan scan = new FloorScan(at(110, 30, 90));
        FakeBallFinder f = finder(110, 50);
        scan.look(at(110, 30, 90), f);
        f.throwOnLook = true;
        scan.look(at(110, 30, 110), f);
        f.throwOnLook = false;
        f.returnNull = true;
        scan.look(at(110, 30, 70), f);
        assertEquals(1, scan.balls().size());
        assertEquals(3, scan.looks());
    }

    @Test
    public void planFromAccumulatedBallsRecordsThemAndTheLooks() {
        FloorScan scan = new FloorScan(at(110, 30, 90));
        scan.look(at(110, 30, 90), finder(110, 50));
        scan.look(at(110, 30, 110), finder(104, 70));
        FloorCommands.plan(at(110, 30, 90), scan, Alliance.BLUE, 4);
        assertEquals(2, FloorCommands.lastSeen().size());
        assertEquals(2, FloorCommands.lastScanLooks());
        assertFalse(FloorCommands.lastCovered().isEmpty());
    }
}
