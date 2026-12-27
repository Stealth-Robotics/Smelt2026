package org.firstinspires.ftc.teamcode.tools;

import com.pedropathing.math.Pose;

public class FieldConstants {
    public static final double FIELD_X_MAX = 141.5;
    public static final double FIELD_Y_MAX = 141.5;

    public static final double FIELD_X_CENTER = FIELD_X_MAX / 2;

    public static final double FIELD_Y_CENTER = FIELD_Y_MAX / 2;

    public static final double ROBOT_WIDTH = 16.98;
    public static final double ROBOT_HEIGHT = 18.0;
    public static final double ROBOT_CENTER_WIDTH = ROBOT_WIDTH / 2;
    public static final double ROBOT_CENTER_HEIGHT = ROBOT_HEIGHT / 2;

    public static final double ROBOT_BLUE_HEADING = Math.toRadians(180);
    public static final double ROBOT_RED_HEADING = Math.toRadians(0);

    // Rests to the Scoring table side Blue wall intake facing away from driver
    public static final Pose BLUE_HIVE_RESET = new Pose(
            FieldConstants.FIELD_X_CENTER + 35,
            FieldConstants.FIELD_Y_CENTER,
            FieldConstants.ROBOT_BLUE_HEADING);

    // Rests to the Audience side Blue wall intake facing away from driver
    public static final Pose BLUE_AUDIENCE_POSE = new Pose(
            FieldConstants.FIELD_X_MAX - FieldConstants.ROBOT_CENTER_HEIGHT,
            FieldConstants.ROBOT_CENTER_WIDTH,
            FieldConstants.ROBOT_BLUE_HEADING);

    // Resets to the Audience side Red wall intake facing away from driver
    public static final Pose RED_AUDIENCE_POSE = new Pose(
            FieldConstants.ROBOT_CENTER_HEIGHT,
            FieldConstants.ROBOT_CENTER_WIDTH,
            FieldConstants.ROBOT_RED_HEADING);

    // Resets to the scoring table side red wall
    public static final Pose RED_HIVE_RESET = new Pose(
            FieldConstants.FIELD_X_CENTER - 35,
                    FieldConstants.FIELD_Y_CENTER,
            FieldConstants.ROBOT_RED_HEADING);

    /**
     * These allow for resetting against the wall while aimed at a hive
     * Should be center of tile not center of hive
     */
    public static final Pose RED_SCORE_SHOOT_HIVE = new Pose(
            FieldConstants.FIELD_X_CENTER - 12,
            FieldConstants.FIELD_Y_MAX - FieldConstants.ROBOT_CENTER_HEIGHT,
            Math.toRadians(90)
    );

    public static final Pose RED_AUDIENCE_SHOOT_HIVE = new Pose(
            FieldConstants.FIELD_X_CENTER - 12,
            FieldConstants.ROBOT_CENTER_HEIGHT,
            Math.toRadians(270));

    public static final Pose BLUE_SCORE_SHOOT_HIVE = new Pose (
            FieldConstants.FIELD_X_CENTER + 12,
            FieldConstants.FIELD_Y_MAX - FieldConstants.ROBOT_CENTER_HEIGHT,
            Math.toRadians(90)
    );

    public static final Pose BLUE_AUDIENCE_SHOOT_HIVE = new Pose(
            FieldConstants.FIELD_X_CENTER + 12,
            FieldConstants.ROBOT_CENTER_HEIGHT,
            Math.toRadians(270)
    );
}
