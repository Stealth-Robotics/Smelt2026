package org.firstinspires.ftc.teamcode.tools;

import com.bylazar.field.CanvasRotation;
import com.bylazar.field.FieldManager;
import com.bylazar.field.FieldPresetParams;
import com.bylazar.field.PanelsField;
import com.bylazar.field.Style;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.CompoundPath;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.Piecewise;
import com.pedropathing.paths.curves.Curve;
import com.pedropathing.paths.curves.Line;

import java.util.ArrayDeque;
import java.util.UUID;

/**
 * Updated for Pedro Pathing 3.x to allow seeing the robot in Panels.
 * This is the Drawing class. It handles the drawing of stuff on Panels Dashboard, like the robot.
 *
 */
public class Drawing {
    public static final double ROBOT_RADIUS = 9; // woah
    private static final int PATH_DRAWING_STEPS = 50;
    private static final int POSE_HISTORY_LENGTH_MS = 1500;
    private static final long POSE_HISTORY_UPDATE_MS = 50;
    private static final int POSE_HISTORY_SIZE = POSE_HISTORY_LENGTH_MS / (int) POSE_HISTORY_UPDATE_MS;

    private static final String FIELD_BACKGROUND_RESOURCE = "biobuzz-dark-141_5.png";

    private static final FieldManager panelsField = PanelsField.INSTANCE.getField();
    private static final ArrayDeque<Pose> poseHistory = new ArrayDeque<>(POSE_HISTORY_SIZE);
    private static long lastPoseHistoryUpdateMs = 0L;
    private static UUID fieldBackgroundId = null;

    private static final Style robotLook = new Style(
            "", "#00FF33", 0.75
    );
    private static final Style historyLook = new Style(
            "", "#00FF33", 0.75
    );
    private static final Style mt2Look = new Style(
            "", "#FF9800", 0.75
    );

    private static final Style mt1Look = new Style(
            "", "#0062FF", .75
    );

    /**
     * This prepares Panels Field for using Pedro offsets and clears previous pose history.
     */
    public static void init() {
        FieldPresetParams params = new FieldPresetParams();
        params.setName("Pedro Pathing");
        params.setOffsetX(-FieldConstants.FIELD_X_CENTER);
        params.setOffsetY(-FieldConstants.FIELD_Y_CENTER);
        params.setFlipY(true);
        params.setReverseXY(false);
        params.setRotation(CanvasRotation.DEG_90);
        panelsField.setOffsets(params);
        if (fieldBackgroundId == null) {
            try {
                fieldBackgroundId = panelsField.registerImage(FIELD_BACKGROUND_RESOURCE);
            } catch (Exception e) {
                fieldBackgroundId = panelsField.registerImage(PanelsField.INSTANCE.getImages().getBIOBUZZ().getDARK());
            }
        }
        panelsField.setBackground(fieldBackgroundId);

        clearPoseHistory();
    }

    /**
     * This draws everything that will be used in the Follower's telemetry debug output.
     *
     * @param follower Pedro Follower instance.
     */
    public static void drawDebug(Follower follower) {
        drawDebug(follower, null, null);
    }

    /**
     * This draws everything that will be used in the Follower's telemetry debug output,
     * along with an optional Limelight camera botpose.
     *
     * @param follower      Pedro Follower instance.
     * @param mt2Pose optional Limelight botpose (can be null).
     */
    public static void drawDebug(Follower follower, Pose mt2Pose, Pose mt1Pose) {
        if (follower == null) {
            return;
        }
        Path currentPath = follower.currentPath();
        if (currentPath != null) {
            drawPath(currentPath, robotLook);
            Pose closestPoint = follower.closestPose();
            if (closestPoint != null) {
                drawBlockRobot(closestPoint, robotLook);
            }
        }
        Pose currentPose = follower.pose();
        recordPose(currentPose);
        drawPoseHistory(historyLook);
        drawBlockRobot(currentPose, historyLook);

        if (mt2Pose != null) {
            drawBlockRobot(mt2Pose, mt2Look);
        }

        if (mt1Pose != null) {
            drawBlockRobot(mt1Pose, mt1Look);
        }

        sendPacket();
    }

    /**
     * This draws a robot at a specified Limelight botpose using a specified style.
     *
     * @param pose  the Limelight pose to draw
     * @param style the style to use
     */
    public static void drawLimelightPose(Pose pose, Style style) {
        drawRobot(pose, style);
    }

    /**
     * This draws a robot at a specified Pose with a specified
     * look. The heading is represented as a line.
     *
     * @param pose  the Pose to draw the robot at
     * @param style the parameters used to draw the robot with
     */
    public static void drawRobot(Pose pose, Style style) {
        if (pose == null || !Double.isFinite(pose.x()) || !Double.isFinite(pose.y()) || !Double.isFinite(pose.heading())) {
            return;
        }
        panelsField.setStyle(style);
        panelsField.moveCursor(pose.x(), pose.y());
        panelsField.circle(ROBOT_RADIUS);

        Vector2D v = Vector2D.polar(ROBOT_RADIUS, pose.heading());
        double x1 = pose.x() + v.x() / 2.0;
        double y1 = pose.y() + v.y() / 2.0;
        double x2 = pose.x() + v.x();
        double y2 = pose.y() + v.y();

        panelsField.setStyle(style);
        panelsField.moveCursor(x1, y1);
        panelsField.line(x2, y2);
    }

    /**
     * This draws a robot at a specified Pose. The heading is represented as a line.
     *
     * @param pose the Pose to draw the robot at
     */
    public static void drawRobot(Pose pose) {
        drawRobot(pose, robotLook);
    }

    public static void drawRobot(Pose botPose, Pose mt2Pose) {
        drawRobot(botPose, robotLook);
        drawRobot(mt2Pose, mt2Look);
    }

    public static void drawRobot(Pose botPose, Pose mt2Pose, Pose mt1Pose) {
        drawRobot(botPose, mt2Pose);
        drawRobot(mt1Pose, mt1Look);
    }

    /**
     * This draws a robot as a rotated rectangle at a specified Pose with a specified
     * look, using dimensions from {@link FieldConstants}. The heading is represented as a line.
     *
     * @param pose  the Pose to draw the robot at
     * @param style the parameters used to draw the robot with
     */
    public static void drawBlockRobot(Pose pose, Style style) {
        if (pose == null || !Double.isFinite(pose.x()) || !Double.isFinite(pose.y()) || !Double.isFinite(pose.heading())) {
            return;
        }

        double cos = Math.cos(pose.heading());
        double sin = Math.sin(pose.heading());

        // In FieldConstants, ROBOT_HEIGHT is along the heading axis and ROBOT_WIDTH is perpendicular to it.
        double forwardX = cos * FieldConstants.ROBOT_CENTER_HEIGHT;
        double forwardY = sin * FieldConstants.ROBOT_CENTER_HEIGHT;
        double leftX = -sin * FieldConstants.ROBOT_CENTER_WIDTH;
        double leftY = cos * FieldConstants.ROBOT_CENTER_WIDTH;

        double cx = pose.x();
        double cy = pose.y();

        double flX = cx + forwardX + leftX;
        double flY = cy + forwardY + leftY;
        double frX = cx + forwardX - leftX;
        double frY = cy + forwardY - leftY;
        double brX = cx - forwardX - leftX;
        double brY = cy - forwardY - leftY;
        double blX = cx - forwardX + leftX;
        double blY = cy - forwardY + leftY;

        panelsField.setStyle(style);
        panelsField.moveCursor(flX, flY);
        panelsField.line(frX, frY);
        panelsField.moveCursor(frX, frY);
        panelsField.line(brX, brY);
        panelsField.moveCursor(brX, brY);
        panelsField.line(blX, blY);
        panelsField.moveCursor(blX, blY);
        panelsField.line(flX, flY);

        double x1 = cx + forwardX / 2.0;
        double y1 = cy + forwardY / 2.0;
        double x2 = cx + forwardX;
        double y2 = cy + forwardY;

        panelsField.moveCursor(x1, y1);
        panelsField.line(x2, y2);
    }

    /**
     * This draws a robot as a rotated rectangle at a specified Pose. The heading is represented as a line.
     *
     * @param pose the Pose to draw the robot at
     */
    public static void drawBlockRobot(Pose pose) {
        drawBlockRobot(pose, robotLook);
    }

    public static void drawBlockRobot(Pose botPose, Pose mt2Pose) {
        drawBlockRobot(botPose, robotLook);
        drawBlockRobot(mt2Pose, mt2Look);
    }

    public static void drawBlockRobot(Pose botPose, Pose mt2Pose, Pose mt1Pose) {
        drawBlockRobot(botPose, mt2Pose);
        drawBlockRobot(mt1Pose, mt1Look);
    }

    /**
     * This draws a Path (including CompoundPaths) with a specified look.
     *
     * @param path  the Path to draw
     * @param style the parameters used to draw the Path with
     */
    public static void drawPath(Path path, Style style) {
        if (path == null) {
            return;
        }
        if (path instanceof CompoundPath) {
            for (Piecewise.Segment<Path> segment : ((CompoundPath) path).segments()) {
                drawPath(segment.value(), style);
            }
            return;
        }
        drawCurve(path.curve, style);
    }

    /**
     * This draws a Curve with a specified look.
     *
     * @param curve the Curve to draw
     * @param style the parameters used to draw the Curve with
     */
    public static void drawCurve(Curve curve, Style style) {
        if (curve == null) {
            return;
        }
        panelsField.setStyle(style);
        if (curve instanceof Line) {
            drawSegment(curve.startPoint(), curve.endPoint());
            return;
        }

        Vector2D prev = curve.get(0.0);
        for (int i = 1; i <= PATH_DRAWING_STEPS; i++) {
            double t = (double) i / PATH_DRAWING_STEPS;
            Vector2D next = curve.get(t);
            drawSegment(prev, next);
            prev = next;
        }
    }

    /**
     * Records a pose into the internal pose history buffer at a fixed interval.
     *
     * @param pose the Pose to record
     */
    public static void recordPose(Pose pose) {
        if (pose == null || !Double.isFinite(pose.x()) || !Double.isFinite(pose.y())) {
            return;
        }
        long now = System.currentTimeMillis();
        if (now - lastPoseHistoryUpdateMs < POSE_HISTORY_UPDATE_MS) {
            return;
        }
        lastPoseHistoryUpdateMs = now;
        poseHistory.addLast(pose);
        while (poseHistory.size() > POSE_HISTORY_SIZE) {
            poseHistory.removeFirst();
        }
    }

    /**
     * Clears the internal pose history buffer.
     */
    public static void clearPoseHistory() {
        poseHistory.clear();
        lastPoseHistoryUpdateMs = 0L;
    }

    /**
     * This draws a sequence of poses representing the pose history of the robot.
     *
     * @param poses the poses to draw
     * @param style the parameters used to draw the pose history with
     */
    public static void drawPoseHistory(Iterable<Pose> poses, Style style) {
        if (poses == null) {
            return;
        }
        panelsField.setStyle(style);

        Pose prev = null;
        for (Pose current : poses) {
            if (current == null || !Double.isFinite(current.x()) || !Double.isFinite(current.y())) {
                prev = null;
                continue;
            }
            if (prev != null) {
                panelsField.moveCursor(prev.x(), prev.y());
                panelsField.line(current.x(), current.y());
            }
            prev = current;
        }
    }

    /**
     * This draws the internal pose history of the robot with the specified look.
     *
     * @param style the parameters used to draw the pose history with
     */
    public static void drawPoseHistory(Style style) {
        drawPoseHistory(poseHistory, style);
    }

    /**
     * This draws the internal pose history of the robot.
     */
    public static void drawPoseHistory() {
        drawPoseHistory(poseHistory, historyLook);
    }

    /**
     * This tries to send the current packet to FTControl Panels.
     */
    public static void sendPacket() {
        panelsField.update();
    }

    private static void drawSegment(Vector2D start, Vector2D end) {
        if (start == null || end == null) {
            return;
        }
        if (!Double.isFinite(start.x()) || !Double.isFinite(start.y())
                || !Double.isFinite(end.x()) || !Double.isFinite(end.y())) {
            return;
        }
        panelsField.moveCursor(start.x(), start.y());
        panelsField.line(end.x(), end.y());
    }
}
