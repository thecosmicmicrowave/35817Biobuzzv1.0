package org.firstinspires.ftc.teamcode.autos;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.field.Field;
import org.junit.Test;

import java.util.Arrays;
import java.util.List;

/**
 * Quality Control and Park routes: chains that begin at the start pose, red = blue turned 180 degrees, and the robot
 * stays off the walls and the hive frame, through the paths and the turns between them.
 */
public class SideAutoRoutesTest {

    private static final int SAMPLES = 500;
    private static final double EPS = 1e-6;

    private static final class Route {
        final String name;
        final Object paths;
        final List<Path> inOrder;

        Route(String name, Object paths, List<Path> inOrder) {
            this.name = name;
            this.paths = paths;
            this.inOrder = inOrder;
        }
    }

    private static Route qualityControl(QualityControlRoute r, String side) {
        return new Route(side + " quality control", r, Arrays.asList(r.toshoot(), r.flowerintake(), r.flower1backout(), r.park()));
    }

    private static Route qualityControlVision(QualityControlVisionRoute r, String side) {
        return new Route(side + " quality control vision", r,
                Arrays.asList(r.flowerintake(), r.flower1backout(), r.tovision(), r.park()));
    }

    /** The shot at the start pose, then its park: a second chain from the start pose. */
    private static Route qualityControlVisionShot(QualityControlVisionRoute r, String side) {
        return new Route(side + " quality control vision shot", r, Arrays.asList(r.parkfromstart()));
    }

    private static Route park(ParkRoute r, String side) {
        return new Route(side + " park", r, Arrays.asList(r.park()));
    }

    private static List<Route> blue() {
        return Arrays.asList(qualityControl(new QualityControlRoute.Blue(), "blue"), park(new ParkRoute.Blue(), "blue"),
                qualityControlVision(new QualityControlVisionRoute.Blue(), "blue"),
                qualityControlVisionShot(new QualityControlVisionRoute.Blue(), "blue"));
    }

    private static List<Route> red() {
        return Arrays.asList(qualityControl(new QualityControlRoute.Red(), "red"), park(new ParkRoute.Red(), "red"),
                qualityControlVision(new QualityControlVisionRoute.Red(), "red"),
                qualityControlVisionShot(new QualityControlVisionRoute.Red(), "red"));
    }

    private static List<Route> all() {
        List<Route> routes = new java.util.ArrayList<>(blue());
        routes.addAll(red());
        return routes;
    }

    private static double wrap(double angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }

    @Test
    public void startsAtTheStartPoseAndEachPathStartsWhereThePreviousEnds() {
        for (Route route : all()) {
            Pose start = StartPose.of(route.paths);
            Pose previous = start;
            for (Path path : route.inOrder) {
                Pose first = path.get(0);
                assertEquals(route.name + " x", previous.x(), first.x(), EPS);
                assertEquals(route.name + " y", previous.y(), first.y(), EPS);
                previous = path.endPose();
            }
            assertEquals(route.name + " start heading", 0,
                    wrap(start.heading() - route.inOrder.get(0).get(0).heading()), EPS);
        }
    }

    @Test
    public void redIsBlueTurned180AboutTheCenter() {
        List<Route> blue = blue();
        List<Route> red = red();
        for (int k = 0; k < blue.size(); k++) {
            Pose bs = StartPose.of(blue.get(k).paths);
            Pose rs = StartPose.of(red.get(k).paths);
            assertEquals(red.get(k).name + " start x", Field.SIZE_IN - bs.x(), rs.x(), EPS);
            assertEquals(red.get(k).name + " start y", Field.SIZE_IN - bs.y(), rs.y(), EPS);
            for (int i = 0; i < blue.get(k).inOrder.size(); i++) {
                for (int s = 0; s <= SAMPLES; s++) {
                    double t = (double) s / SAMPLES;
                    Pose b = blue.get(k).inOrder.get(i).get(t);
                    Pose r = red.get(k).inOrder.get(i).get(t);
                    String what = red.get(k).name + " path " + i + " t=" + t;
                    assertEquals(what + " x", Field.SIZE_IN - b.x(), r.x(), EPS);
                    assertEquals(what + " y", Field.SIZE_IN - b.y(), r.y(), EPS);
                    assertEquals(what + " heading", 0, wrap(r.heading() - b.heading() - Math.PI), EPS);
                }
            }
        }
    }

    @Test
    public void robotStaysInsideTheWallsAndOffTheHiveFrame() {
        for (Route route : all()) {
            Pose start = StartPose.of(route.paths);
            // A bumper flush with the wall is fine (rounding puts it a hair past): -1e-6 margin in every wall check.
            assertTrue(route.name + " start pose: a footprint corner is past a wall",
                    Field.insideWalls(start.x(), start.y(), start.heading(), -1e-6));
            Pose previous = start;
            for (int i = 0; i < route.inOrder.size(); i++) {
                Path path = route.inOrder.get(i);
                Pose first = path.get(0);
                double sweep = wrap(first.heading() - previous.heading());
                for (int s = 0; s <= SAMPLES; s++) {
                    double heading = previous.heading() + sweep * s / SAMPLES;
                    String what = route.name + " turn into path " + i + ", heading " + Math.toDegrees(heading);
                    assertTrue(what + ": a footprint corner is past a wall",
                            Field.insideWalls(first.x(), first.y(), heading, -1e-6));
                    assertTrue(what + ": the footprint overlaps the hive frame",
                            Field.clearOfFrame(first.x(), first.y(), heading, 0));
                }
                for (int s = 0; s <= SAMPLES; s++) {
                    Pose p = path.get((double) s / SAMPLES);
                    String what = route.name + " path " + i + " at (" + p.x() + ", " + p.y() + ")";
                    assertTrue(what + ": a footprint corner is past a wall",
                            Field.insideWalls(p.x(), p.y(), p.heading(), -1e-6));
                    assertTrue(what + ": the footprint overlaps the hive frame",
                            Field.clearOfFrame(p.x(), p.y(), p.heading(), 0));
                }
                previous = path.endPose();
            }
        }
    }
}
