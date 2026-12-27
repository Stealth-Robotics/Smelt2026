package org.firstinspires.ftc.teamcode.opmodes;

import android.os.SystemClock;

import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.subsystems.RobotSystem;
import org.firstinspires.ftc.teamcode.tools.PoseTracker;
import org.stealthrobotics.library.Alliance;
import org.stealthrobotics.library.opmodes.StealthOpMode;

/**
 * Base OpMode for TeamCode that configures telemetry, Panels field drawing,
 * gamepads, and {@link RobotSystem} in one place.
 * Subclasses overriding {@link #initialize()} must call {@code super.initialize()}.
 */
public class BioBuzzOpMode extends StealthOpMode {
    protected GamepadEx driver;
    protected GamepadEx operator;
    protected RobotSystem robot;

    @Override
    public void initialize() {
        StealthOpMode.telemetry = new JoinedTelemetry(
                telemetry,
                PanelsTelemetry.INSTANCE.getFtcTelemetry()
        );

        driver = new GamepadEx(gamepad1);
        operator = new GamepadEx(gamepad2);
        robot = new RobotSystem(hardwareMap, driver, operator);
        robot.getStick().setCylonLed(15);
    }

    @Override
    public void opModeEnded() {
        PoseTracker.setPose(robot.getDrive().getPose());
        super.opModeEnded();
        robot.getStick().setOffNiftyLed();
        robot.getStick().periodic();
        SystemClock.sleep(51);
        robot.getStick().periodic();
        telemetry.addLine("opModeEnded");
        SystemClock.sleep(51);
        robot.getStick().periodic();
    }

    @Override
    public void onStart() {
        super.onStart();
       // robot.getStick().setNiftyLed(31);

    }

    @Override
    public void whileWaitingToStart() {
        super.whileWaitingToStart();
        Pose pose = robot.getDrive().getPose();
        robot.updateCameraPipeline(pose);

        telemetry.addData("Alliance", Alliance.get());
        telemetry.addData("Camera Pipeline", robot.getCamera().getCurrentPipeline());
        telemetry.addData("Stored Pose Valid", PoseTracker.isPoseValid());
        telemetry.addData("Current Pose", "Tx: %.2f, Ty: %.2f, Z: %.2f", pose.x(), pose.y(),  Math.toDegrees(pose.heading()));
        robot.getStick().periodic();

    }
}
