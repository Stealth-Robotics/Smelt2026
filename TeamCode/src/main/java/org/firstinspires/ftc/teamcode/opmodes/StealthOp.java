package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.tools.PoseTracker;
import org.stealthrobotics.library.Alliance;


public class StealthOp extends BioBuzzOpMode {

    @Override
    public void initialize() {
        super.initialize();
        robot.configureBindings();
    }

    @TeleOp(name = "TeleOp Blue Alliance", group = "A")
    public static class BlueOp extends StealthOp {}

    @TeleOp(name = "TeleOp Red Alliance", group = "A")
    public static class RedOp extends StealthOp {}

    @Override
    public void whileWaitingToStart() {
        super.whileWaitingToStart();
        robot.updateCameraPipeline();
        Pose pose = robot.getDrive().getPose();

        telemetry.addData("Alliance", Alliance.get());
        telemetry.addData("Camera Pipeline", robot.getCamera().getCurrentPipeline());
        telemetry.addData("Stored Pose Valid", PoseTracker.isPoseValid());
        telemetry.addData("Current Pose", "Tx: %.2f, Ty: %.2f, Z: %.2f", pose.x(), pose.y(),  Math.toDegrees(pose.heading()));

    }

}
