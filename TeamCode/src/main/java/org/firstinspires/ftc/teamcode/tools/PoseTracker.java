package org.firstinspires.ftc.teamcode.tools;

import com.pedropathing.math.Pose;

public class PoseTracker {

    private static boolean poseValid = false;
    private static Pose lastPose = null;

    public static void setPose(Pose pose){

        if (pose == null || (pose.x() == 0 && pose.y() == 0) && pose.heading() == 0){
            return;
        }

        lastPose = pose;
        poseValid = true;
    }

    public static Pose getPose(){

        return lastPose;
    }

    public static boolean isPoseValid(){
        return poseValid;
    }

    public static void reset(){
        lastPose = null;
        poseValid = false;
    }

}
