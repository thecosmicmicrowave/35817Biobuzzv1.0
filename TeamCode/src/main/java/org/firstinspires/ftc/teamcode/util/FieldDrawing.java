package org.firstinspires.ftc.teamcode.util;

import com.bylazar.field.FieldManager;
import com.bylazar.field.PanelsField;
import com.bylazar.field.Style;
import com.pedropathing.math.Pose;
import org.firstinspires.ftc.teamcode.field.Field;

public final class FieldDrawing {

    public static final double ROBOT_RADIUS_IN = 9;

    private static final FieldManager FIELD = PanelsField.INSTANCE.getField();
    private static final Style ROBOT_STYLE = new Style("", "#3F51B5", 0.75);
    private static final double LINE_WIDTH = 0.75;

    private FieldDrawing() {
    }

    public static void robot(Pose pose) {
        FIELD.setOffsets(PanelsField.INSTANCE.getPresets().getPEDRO_PATHING());
        if (pose == null || !Double.isFinite(pose.x()) || !Double.isFinite(pose.y())
                || !Double.isFinite(pose.heading())) {
            FIELD.update();
            return;
        }
        FIELD.setStyle(ROBOT_STYLE);
        FIELD.moveCursor(pose.x(), pose.y());
        FIELD.circle(ROBOT_RADIUS_IN);
        FIELD.moveCursor(pose.x(), pose.y());
        FIELD.line(pose.x() + ROBOT_RADIUS_IN * Math.cos(pose.heading()),
                pose.y() + ROBOT_RADIUS_IN * Math.sin(pose.heading()));
        FIELD.update();
    }

    public static void line(double x1, double y1, double x2, double y2, String color) {
        if (!Double.isFinite(x1) || !Double.isFinite(y1) || !Double.isFinite(x2) || !Double.isFinite(y2)) {
            return;
        }
        FIELD.setOffsets(PanelsField.INSTANCE.getPresets().getPEDRO_PATHING());
        FIELD.setStyle("", color, LINE_WIDTH);
        FIELD.moveCursor(x1, y1);
        FIELD.line(x2, y2);
    }

    /** Square of side 2 * half centered on (x, y). */
    public static void box(double x, double y, double half, String color) {
        rect(x - half, y - half, x + half, y + half, color);
    }

    public static void rect(double minX, double minY, double maxX, double maxY, String color) {
        line(minX, minY, maxX, minY, color);
        line(maxX, minY, maxX, maxY, color);
        line(maxX, maxY, minX, maxY, color);
        line(minX, maxY, minX, minY, color);
    }

    /** The floor obstacles (hive rails, flowers) and, lighter, the border the pickup and live drives keep. */
    public static void obstacles() {
        double b = Field.OBSTACLE_BORDER_IN;
        for (int i = 0; i < Field.OBSTACLES; i++) {
            double minX = Field.obstacle(i, 0);
            double maxX = Field.obstacle(i, 1);
            double minY = Field.obstacle(i, 2);
            double maxY = Field.obstacle(i, 3);
            rect(minX, minY, maxX, maxY, OBSTACLE_COLOR);
            rect(minX - b, minY - b, maxX + b, maxY + b, OBSTACLE_BORDER_COLOR);
        }
    }

    private static final String OBSTACLE_COLOR = "#FF9800";
    private static final String OBSTACLE_BORDER_COLOR = "#FFE0B2";

    public static void circle(double x, double y, double radius, String color) {
        if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(radius)) {
            return;
        }
        FIELD.setOffsets(PanelsField.INSTANCE.getPresets().getPEDRO_PATHING());
        FIELD.setStyle("", color, LINE_WIDTH);
        FIELD.moveCursor(x, y);
        FIELD.circle(radius);
    }
}
