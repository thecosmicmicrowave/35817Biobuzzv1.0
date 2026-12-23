package org.firstinspires.ftc.teamcode.field;

import com.bylazar.configurables.annotations.Configurable;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/**
 * Routes around the floor obstacles (Field: the hive rails and the flowers, with their border) for a robot that keeps
 * one heading: the shortest chain of straight legs through the corners of the obstacles grown by the footprint, the
 * footprint inside the walls and off the other alliance's half. Under the hive is open floor, so a route may go
 * beneath it between the rails. Extra boxes (balls, nectar) can be added as obstacles too.
 * <p>
 * At one heading the footprint's bounding box is a fixed box around the centre, so "the footprint's box stays off this
 * obstacle" is "the centre stays out of the obstacle grown by that box": exact for headings along the field axes,
 * a little cautious at others. Pure geometry, any alliance (red is planned as blue turned 180 degrees).
 */
@Configurable
public final class Navigator {

    /** Corners are passed this far outside the grown obstacles, inches (Pedro does not hit a corner exactly). */
    public static double CORNER_CLEARANCE_IN = 1.0;

    /** The footprint keeps this far from the walls, inches. */
    public static double WALL_MARGIN_IN = 1.0;

    private static final double EPS = 1e-9;

    private Navigator() {
    }

    /**
     * Waypoints from (fx, fy) to (tx, ty) for a robot facing heading the whole way, the last one the target; the start
     * is not included. Empty if the straight line is already clear; null if there is no route. extraBoxes: more
     * obstacles, each {minX, maxX, minY, maxY} (blue or red field inches as given; grown like the rest, no border).
     */
    public static List<double[]> route(double fx, double fy, double tx, double ty, double heading, Alliance alliance,
                                       List<double[]> extraBoxes) {
        if (alliance == Alliance.RED) {
            double s = Field.SIZE_IN;
            List<double[]> blueExtra = new ArrayList<>();
            for (double[] b : extraBoxes) {
                blueExtra.add(new double[] {s - b[1], s - b[0], s - b[3], s - b[2]});
            }
            List<double[]> blue = route(s - fx, s - fy, s - tx, s - ty, heading + Math.PI, Alliance.BLUE, blueExtra);
            if (blue == null) {
                return null;
            }
            List<double[]> red = new ArrayList<>();
            for (double[] p : blue) {
                red.add(new double[] {s - p[0], s - p[1]});
            }
            return red;
        }
        Space space = new Space(heading, fx, tx, extraBoxes);
        return space.shortest(fx, fy, tx, ty);
    }

    /** route() with no extra boxes. */
    public static List<double[]> route(double fx, double fy, double tx, double ty, double heading, Alliance alliance) {
        return route(fx, fy, tx, ty, heading, alliance, Collections.<double[]>emptyList());
    }

    /**
     * Points a robot facing heading could detour to (blue or red as given): the corners of the grown obstacles, each
     * on free floor. For the floor pickup's "plan from somewhere else" try.
     */
    public static List<double[]> corners(double heading, Alliance alliance, double fromX) {
        if (alliance == Alliance.RED) {
            double s = Field.SIZE_IN;
            List<double[]> out = new ArrayList<>();
            for (double[] p : corners(heading + Math.PI, Alliance.BLUE, s - fromX)) {
                out.add(new double[] {s - p[0], s - p[1]});
            }
            return out;
        }
        Space space = new Space(heading, fromX, fromX, Collections.<double[]>emptyList());
        List<double[]> out = new ArrayList<>();
        for (double[] n : space.nodes) {
            if (space.free(n[0], n[1])) {
                out.add(n);
            }
        }
        return out;
    }

    /** Length of the chain from (fx, fy) through the waypoints, inches. */
    public static double length(double fx, double fy, List<double[]> waypoints) {
        double total = 0;
        double x = fx;
        double y = fy;
        for (double[] p : waypoints) {
            total += Math.hypot(p[0] - x, p[1] - y);
            x = p[0];
            y = p[1];
        }
        return total;
    }

    /** Blue configuration space at one heading: where the robot centre may be. */
    private static final class Space {
        final double minCx;
        final double maxCx;
        final double minCy;
        final double maxCy;
        /** Grown obstacles, {minX, maxX, minY, maxY}: the centre must stay outside (touching is fine). */
        final List<double[]> grown = new ArrayList<>();
        final List<double[]> nodes = new ArrayList<>();

        Space(double heading, double fx, double tx, List<double[]> extraBoxes) {
            // The footprint's bounding box around the centre at this heading.
            double[] corners = new double[8];
            Field.footprintCorners(0, 0, heading, corners);
            double loX = Double.MAX_VALUE;
            double hiX = -Double.MAX_VALUE;
            double loY = Double.MAX_VALUE;
            double hiY = -Double.MAX_VALUE;
            for (int i = 0; i < 8; i += 2) {
                loX = Math.min(loX, corners[i]);
                hiX = Math.max(hiX, corners[i]);
                loY = Math.min(loY, corners[i + 1]);
                hiY = Math.max(hiY, corners[i + 1]);
            }
            // Walls; our half: the footprint stays right of the centre line, or no further over than the start or
            // target already is.
            double half = Math.min(Field.SIZE_IN / 2 - loX, Math.min(fx, tx));
            minCx = Math.max(WALL_MARGIN_IN - loX, half);
            maxCx = Field.SIZE_IN - WALL_MARGIN_IN - hiX;
            minCy = WALL_MARGIN_IN - loY;
            maxCy = Field.SIZE_IN - WALL_MARGIN_IN - hiY;
            double b = Field.OBSTACLE_BORDER_IN;
            for (int i = 0; i < Field.OBSTACLES; i++) {
                grow(Field.obstacle(i, 0) - b, Field.obstacle(i, 1) + b, Field.obstacle(i, 2) - b,
                        Field.obstacle(i, 3) + b, loX, hiX, loY, hiY);
            }
            for (double[] box : extraBoxes) {
                grow(box[0], box[1], box[2], box[3], loX, hiX, loY, hiY);
            }
        }

        private void grow(double minX, double maxX, double minY, double maxY, double loX, double hiX, double loY,
                          double hiY) {
            double[] g = {minX - hiX, maxX - loX, minY - hiY, maxY - loY};
            grown.add(g);
            double c = CORNER_CLEARANCE_IN;
            nodes.add(new double[] {g[0] - c, g[2] - c});
            nodes.add(new double[] {g[1] + c, g[2] - c});
            nodes.add(new double[] {g[1] + c, g[3] + c});
            nodes.add(new double[] {g[0] - c, g[3] + c});
        }

        boolean free(double x, double y) {
            if (x < minCx - EPS || x > maxCx + EPS || y < minCy - EPS || y > maxCy + EPS) {
                return false;
            }
            for (double[] g : grown) {
                if (x > g[0] + EPS && x < g[1] - EPS && y > g[2] + EPS && y < g[3] - EPS) {
                    return false;
                }
            }
            return true;
        }

        /** The straight leg stays in the walls and out of every grown obstacle's inside. */
        boolean clear(double ax, double ay, double bx, double by) {
            if (!free(ax, ay) || !free(bx, by)) {
                return false; // the walls and half are one box: both ends in it = the whole leg in it
            }
            for (double[] g : grown) {
                if (crosses(ax, ay, bx, by, g)) {
                    return false;
                }
            }
            return true;
        }

        /** Shortest chain (Dijkstra over start, target and the free nodes); empty if the line is clear. */
        List<double[]> shortest(double fx, double fy, double tx, double ty) {
            if (clear(fx, fy, tx, ty)) {
                return new ArrayList<>(Collections.singletonList(new double[] {tx, ty}));
            }
            List<double[]> pts = new ArrayList<>();
            pts.add(new double[] {fx, fy});
            pts.add(new double[] {tx, ty});
            for (double[] n : nodes) {
                if (free(n[0], n[1])) {
                    pts.add(n);
                }
            }
            int n = pts.size();
            double[] dist = new double[n];
            int[] prev = new int[n];
            boolean[] done = new boolean[n];
            Arrays.fill(dist, Double.MAX_VALUE);
            Arrays.fill(prev, -1);
            dist[0] = 0;
            for (int iter = 0; iter < n; iter++) {
                int u = -1;
                for (int i = 0; i < n; i++) {
                    if (!done[i] && dist[i] < Double.MAX_VALUE && (u < 0 || dist[i] < dist[u])) {
                        u = i;
                    }
                }
                if (u < 0 || u == 1) {
                    break;
                }
                done[u] = true;
                for (int v = 0; v < n; v++) {
                    if (done[v] || v == u) {
                        continue;
                    }
                    double[] a = pts.get(u);
                    double[] c = pts.get(v);
                    if (!clear(a[0], a[1], c[0], c[1])) {
                        continue;
                    }
                    double d = dist[u] + Math.hypot(c[0] - a[0], c[1] - a[1]);
                    if (d < dist[v]) {
                        dist[v] = d;
                        prev[v] = u;
                    }
                }
            }
            if (prev[1] < 0) {
                return null;
            }
            List<double[]> chain = new ArrayList<>();
            for (int at = 1; at != 0; at = prev[at]) {
                chain.add(0, pts.get(at));
            }
            return chain;
        }
    }

    /** The open segment a-b passes through the inside of box g (Liang-Barsky, touching does not count). */
    static boolean crosses(double ax, double ay, double bx, double by, double[] g) {
        double minX = g[0] + EPS;
        double maxX = g[1] - EPS;
        double minY = g[2] + EPS;
        double maxY = g[3] - EPS;
        double dx = bx - ax;
        double dy = by - ay;
        double t0 = 0;
        double t1 = 1;
        double[] p = {-dx, dx, -dy, dy};
        double[] q = {ax - minX, maxX - ax, ay - minY, maxY - ay};
        for (int i = 0; i < 4; i++) {
            if (Math.abs(p[i]) < 1e-12) {
                if (q[i] <= 0) {
                    return false;
                }
            } else {
                double t = q[i] / p[i];
                if (p[i] < 0) {
                    t0 = Math.max(t0, t);
                } else {
                    t1 = Math.min(t1, t);
                }
                if (t0 >= t1) {
                    return false;
                }
            }
        }
        return true;
    }
}
