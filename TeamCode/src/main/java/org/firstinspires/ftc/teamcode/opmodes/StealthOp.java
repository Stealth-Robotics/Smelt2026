package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;


public class StealthOp extends BioBuzzOpMode {

    @Override
    public void initialize() {
        super.initialize();
        robot.configureBindings();
        //robot.setUpdatePose(true);
    }

    @TeleOp(name = "TeleOp Blue Alliance", group = "A")
    public static class BlueOp extends StealthOp {}

    @TeleOp(name = "TeleOp Red Alliance", group = "A")
    public static class RedOp extends StealthOp {}

    @Override
    public void whileWaitingToStart() {
        super.whileWaitingToStart();
    }

}
