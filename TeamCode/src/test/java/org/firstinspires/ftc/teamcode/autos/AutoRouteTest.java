package org.firstinspires.ftc.teamcode.autos;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.field.HiveCell;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/** The 2 Tip route: a chain, red = blue turned 180 degrees, starts at the start pose, never hits a wall or the hive frame. */
public class AutoRouteTest {

    /** Path names in MainAuto2Tip's routine order up to the branch. Keep in step with inRoutineOrder and the routine. */
    private static final List<String> COMMON = Arrays.asList(
            "intakegarden", "gardencheckpass", "hivebshoot", "flowerintake", "hivebcheck", "flower2prep",
            "flowertake");
    /** Made B (the hive read A up at the check), then missed B. */
    private static final List<String> MADE = Arrays.asList("hiveashoot", "parkmade");
    private static final List<String> MISSED = Arrays.asList("hivebreshoot", "parkmissed");
    private static final boolean[] BRANCHES = {true, false};
    private static final int SAMPLES = 500;
    private static final double EPS = 1e-6;

    private double[] savedFrame;

    @Before
    public void setUp() {
        savedFrame = new double[] {Field.FRAME_MIN_X, Field.FRAME_MAX_X, Field.FRAME_MIN_Y, Field.FRAME_MAX_Y};
        Field.FRAME_MIN_X = 52.5 - (144 - Field.SIZE_IN) / 2;
        Field.FRAME_MAX_X = 91.5 - (144 - Field.SIZE_IN) / 2;
        Field.FRAME_MIN_Y = 47.3 - (144 - Field.SIZE_IN) / 2;
        Field.FRAME_MAX_Y = 96.7 - (144 - Field.SIZE_IN) / 2;
    }

    @After
    public void tearDown() {
        Field.FRAME_MIN_X = savedFrame[0];
        Field.FRAME_MAX_X = savedFrame[1];
        Field.FRAME_MIN_Y = savedFrame[2];
        Field.FRAME_MAX_Y = savedFrame[3];
    }

    /** One branch's paths in routine order: made = hiveashoot, parkmade; missed = hivebreshoot, parkmissed. */
    private static List<Path> inRoutineOrder(AutoRoute route, boolean made) {
        List<Path> paths = new ArrayList<>(Arrays.asList(route.intakegarden(), route.gardencheckpass(),
                route.hivebshoot(), route.flowerintake(), route.hivebcheck(), route.flower2prep(),
                route.flowertake()));
        if (made) {
            paths.add(route.hiveashoot());
            paths.add(route.parkmade());
        } else {
            paths.add(route.hivebreshoot());
            paths.add(route.parkmissed());
        }
        return paths;
    }

    private static List<String> names(boolean made) {
        List<String> names = new ArrayList<>(COMMON);
        names.addAll(made ? MADE : MISSED);
        return names;
    }

    private static String branch(boolean made) {
        return made ? "made" : "missed";
    }

    private static List<AutoRoute> routes() {
        return Arrays.asList(new AutoRoute.Blue(), new AutoRoute.Red());
    }

    private static String name(AutoRoute route) {
        return route instanceof AutoRoute.Red ? "red" : "blue";
    }

    /** Angle wrapped to (-pi, pi]. Pedro keeps headings in [0, 2 pi). */
    private static double wrap(double angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }

    @Test
    public void pedroPathBuildsAndSamplesOnTheJvm() {
        Path path = Paths.line(new Pose(0, 0, 0), new Pose(10, 0, 0)).constant(0);
        Pose middle = path.get(0.5);
        assertEquals(5, middle.x(), EPS);
        assertEquals(0, middle.y(), EPS);
    }

    @Test
    public void eachPathStartsWhereThePreviousEnds() {
        for (AutoRoute route : routes()) {
            for (boolean made : BRANCHES) {
                List<Path> paths = inRoutineOrder(route, made);
                List<String> names = names(made);
                for (int i = 1; i < paths.size(); i++) {
                    Pose end = paths.get(i - 1).endPose();
                    Pose start = paths.get(i).get(0);
                    String what = name(route) + " " + branch(made) + " " + names.get(i - 1) + " -> " + names.get(i);
                    assertEquals(what + " x", end.x(), start.x(), EPS);
                    assertEquals(what + " y", end.y(), start.y(), EPS);
                }
            }
        }
    }

    /** The drawn blue poses, so a typo in the export shows (flower poses: the old route's adjusted ones). */
    @Test
    public void blueEndsAtTheDrawnPoses() {
        AutoRoute blue = new AutoRoute.Blue();
        assertAt("start", blue.intakegarden().get(0), 110.4655, 133.1235);
        assertAt("intakegarden", blue.intakegarden().endPose(), 133.0, 132.9707); // x 133: old 2 Tip, user 2026-11-22
        assertAt("gardencheckpass", blue.gardencheckpass().endPose(), 107.1633, 112.3193);
        assertAt("hivebshoot", blue.hivebshoot().endPose(), 94.70, 19.42);
        assertAt("flowerintake", blue.flowerintake().endPose(), 94.9125, 13.5716);
        assertAt("hivebcheck", blue.hivebcheck().endPose(), 121.9821, 44.4043);
        assertAt("flower2prep", blue.flower2prep().endPose(), 123.4717, 94.3375);
        assertAt("flowertake", blue.flowertake().endPose(), 127.1933, 93.8924);
        assertAt("hiveashoot", blue.hiveashoot().endPose(), 107.6729, 119.4958);
        assertAt("parkmade", blue.parkmade().endPose(), 130.9716, 45.7937);
        assertAt("hivebreshoot", blue.hivebreshoot().endPose(), 94.6085, 21.9730);
        assertAt("parkmissed", blue.parkmissed().endPose(), 124.4839, 22.7614);
        assertEquals("flowerintake heading", 270, Math.toDegrees(blue.flowerintake().endPose().heading()), 1e-6);
        assertEquals("flowertake heading", 0, Math.toDegrees(wrap(blue.flowertake().endPose().heading())), 1e-6);
        assertEquals("flower2prep ends at heading 0", 0,
                Math.toDegrees(wrap(blue.flower2prep().endPose().heading())), 1e-6);
    }

    private static void assertAt(String what, Pose pose, double x, double y) {
        assertEquals(what + " x", x, pose.x(), EPS);
        assertEquals(what + " y", y, pose.y(), EPS);
    }

    /**
     * Robot.pickCellBySide aims the turret (and the OV9281 on it) by the robot's y: at each shooting and check pose it
     * must pick the cell the routine means. Blue: A at hiveashoot; B at hivebshoot, flowerintake (start and end),
     * hivebcheck and hivebreshoot. Red: the same cells (its route is blue turned 180 degrees).
     */
    @Test
    public void turretPicksTheRightCellAtEachShotAndTheCheck() {
        for (AutoRoute route : routes()) {
            Alliance alliance = route instanceof AutoRoute.Red ? Alliance.RED : Alliance.BLUE;
            assertCell(alliance, "hivebshoot", route.hivebshoot().endPose(), HiveCell.B);
            assertCell(alliance, "flowerintake start", route.flowerintake().get(0), HiveCell.B);
            assertCell(alliance, "flowerintake end", route.flowerintake().endPose(), HiveCell.B);
            assertCell(alliance, "hivebcheck", route.hivebcheck().endPose(), HiveCell.B);
            assertCell(alliance, "hiveashoot", route.hiveashoot().endPose(), HiveCell.A);
            assertCell(alliance, "hivebreshoot", route.hivebreshoot().endPose(), HiveCell.B);
        }
    }

    private static void assertCell(Alliance alliance, String what, Pose pose, HiveCell expected) {
        // Either cell as the one held before: the pose must be outside the side-switch deadband.
        for (HiveCell before : HiveCell.values()) {
            assertEquals(alliance + " " + what + " at y " + pose.y() + " (held " + before + ")", expected,
                    Field.cellOnSide(alliance, pose.y(), before));
        }
    }

    @Test
    public void startPoseIsTheFirstPathsStart() {
        for (AutoRoute route : routes()) {
            Pose start = StartPose.of(route);
            Pose first = route.intakegarden().get(0);
            assertEquals(name(route) + " x", start.x(), first.x(), EPS);
            assertEquals(name(route) + " y", start.y(), first.y(), EPS);
            assertEquals(name(route) + " heading", 0, wrap(start.heading() - first.heading()), EPS);
        }
    }

    @Test
    public void redIsBlueTurned180AboutTheCenter() {
        for (boolean made : BRANCHES) {
            List<Path> blue = inRoutineOrder(new AutoRoute.Blue(), made);
            List<Path> red = inRoutineOrder(new AutoRoute.Red(), made);
            List<String> names = names(made);
            for (int i = 0; i < blue.size(); i++) {
                for (int s = 0; s <= SAMPLES; s++) {
                    double t = (double) s / SAMPLES;
                    Pose b = blue.get(i).get(t);
                    Pose r = red.get(i).get(t);
                    String what = names.get(i) + " t=" + t;
                    assertEquals(what + " x", Field.SIZE_IN - b.x(), r.x(), EPS);
                    assertEquals(what + " y", Field.SIZE_IN - b.y(), r.y(), EPS);
                    assertEquals(what + " heading", 0, wrap(r.heading() - b.heading() - Math.PI), EPS);
                }
            }
        }
    }

    /**
     * Where one path's end heading differs from the next path's start heading, the robot turns about in place at the
     * join before it gets going: that whole sweep must stay off the walls and the hive frame.
     */
    @Test
    public void turnsBetweenPathsAreClear() {
        List<String> problems = new ArrayList<>();
        for (AutoRoute route : routes()) {
            for (boolean made : BRANCHES) {
                List<Path> paths = inRoutineOrder(route, made);
                List<String> names = names(made);
                for (int i = 1; i < paths.size(); i++) {
                    Pose from = paths.get(i - 1).endPose();
                    Pose to = paths.get(i).get(0);
                    double sweep = wrap(to.heading() - from.heading());
                    for (int s = 0; s <= SAMPLES; s++) {
                        double heading = from.heading() + sweep * s / SAMPLES;
                        String what = name(route) + " " + branch(made) + " turn " + names.get(i - 1) + " -> "
                                + names.get(i) + ", heading " + Math.toDegrees(heading) + " deg";
                        if (!Field.insideWalls(to.x(), to.y(), heading, i == 1 ? -INTAKE_PUSH_IN : 0)) {
                            problems.add(what + ": a footprint corner is past a wall");
                            break;
                        }
                        if (!Field.clearOfFrame(to.x(), to.y(), heading, 0)) {
                            problems.add(what + ": the footprint overlaps the hive frame");
                            break;
                        }
                    }
                }
            }
        }
        assertTrue(problems.size() + " turn(s) hit something (first sample of each): " + problems,
                problems.isEmpty());
    }

    /**
     * The garden intake drives into the wall on purpose (pushes against it): this much past is allowed on that path and
     * within 12 in of where it ends (the next path sliding down the wall until the bumper clears).
     */
    private static final double INTAKE_PUSH_IN = 1.5;

    @Test
    public void robotStaysInsideTheWallsAndOffTheHiveFrame() {
        List<String> problems = new ArrayList<>();
        for (AutoRoute route : routes()) {
            for (boolean made : BRANCHES) {
                List<Path> paths = inRoutineOrder(route, made);
                List<String> names = names(made);
                for (int i = 0; i < paths.size(); i++) {
                    for (int s = 0; s <= SAMPLES; s++) {
                        double t = (double) s / SAMPLES;
                        Pose p = paths.get(i).get(t);
                        String what = name(route) + " " + branch(made) + " " + names.get(i) + " t=" + t + " at ("
                                + p.x() + ", " + p.y() + ", " + Math.toDegrees(p.heading()) + " deg)";
                        Pose push = route.intakegarden().endPose();
                        boolean pushing = "intakegarden".equals(names.get(i))
                                || Math.hypot(p.x() - push.x(), p.y() - push.y()) < 12;
                        double wallMargin = pushing ? -INTAKE_PUSH_IN : 0;
                        if (!Field.insideWalls(p.x(), p.y(), p.heading(), wallMargin)) {
                            problems.add(what + ": a footprint corner is past a wall");
                            break;
                        }
                        if (!Field.clearOfFrame(p.x(), p.y(), p.heading(), 0)) {
                            problems.add(what + ": the footprint overlaps the hive frame");
                            break;
                        }
                    }
                }
            }
        }
        assertTrue(problems.size() + " path(s) hit something (first sample of each): " + problems,
                problems.isEmpty());
    }
}
