package org.firstinspires.ftc.teamcode.opmodes;

import com.arcrobotics.ftclib.command.Command;
import com.arcrobotics.ftclib.command.RunCommand;
import com.arcrobotics.ftclib.controller.PIDFController;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;

@TeleOp(name = "Test Shooter PID", group = "Tests")
public class TestShooterPid extends BioBuzzOpMode {

    private double kf = 0.000215;
    private double kp = 0.0025; //0.002;

    private double ki = 0.0; //0.00005
    private double kd = 0.00002; //0.00001;

    private static final double[] stepSizes = {0.01, 0.001, 0.0001, 0.00001, 0.000001};

    private int stepIndex = 1;

    private boolean shootToggle = false;

    @Override
    public void initialize() {
        super.initialize();
        stepIndex = 1;
        configBindings();
        robot.getShooter().setController(kp, ki,kd, kf);
        schedule(this.printInfo());
    }

    private void configBindings() {

        robot.configDriverBindings();

        ShooterSubsystem shooter = robot.getShooter();
        operator.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER).whenPressed(()->{
            shootToggle = !shootToggle;
            if (shootToggle) {
                shooter.setStartShoot(true);
            }else {
                shooter.stop();
            }
        });

        operator.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER).whenPressed(()->{
            // Runs a fixed distance for testing
            shooter.setDistance(60);
//            shootToggle = true;
//        }).whenReleased(()-> {
//            shooter.stop();
//            shootToggle = false;
        });

        operator.getGamepadButton(GamepadKeys.Button.B).whenPressed(() -> {
           stepIndex = (stepIndex + 1) % stepSizes.length;
        });

        operator.getGamepadButton(GamepadKeys.Button.X).whenPressed(() -> {
            stepIndex = (stepIndex - 1 + stepSizes.length) % stepSizes.length;
        });

        operator.getGamepadButton(GamepadKeys.Button.DPAD_RIGHT).whenPressed(()-> {
           kf += stepSizes[stepIndex];
            shooter.setController(kp, ki, kd, kf);
        });

        operator.getGamepadButton(GamepadKeys.Button.DPAD_LEFT).whenPressed(()->{
            kf -= stepSizes[stepIndex];
            shooter.setController(kp, ki, kd, kf);
        });

        operator.getGamepadButton(GamepadKeys.Button.DPAD_UP).whenPressed(()-> {
            kp += stepSizes[stepIndex];
            shooter.setController(kp, ki, kd, kf);
        });

        operator.getGamepadButton(GamepadKeys.Button.DPAD_DOWN).whenPressed(()->{
            kp -= stepSizes[stepIndex];
            shooter.setController(kp, ki, kd, kf);
        });

        operator.getGamepadButton(GamepadKeys.Button.Y).whenPressed(()->{
            kd += stepSizes[stepIndex];
            shooter.setController(kp, ki, kd, kf);
        });

        operator.getGamepadButton(GamepadKeys.Button.A).whenPressed(()->{
            kd -= stepSizes[stepIndex];
            shooter.setController(kp, ki, kd, kf);
        });


    }

    public Command printInfo() {
        return new RunCommand(() -> {
            PIDFController shooterPid = robot.getShooter().getShooterPid();
            telemetry.addData("K Step Index", stepIndex);
            telemetry.addData("K Step Value", "%.6f", stepSizes[stepIndex]);
            telemetry.addData("KD", "%.6f", shooterPid.getD());
            telemetry.addData("KF", "%.6f", kf);
            telemetry.addData("KF Compensation", "%.6f", shooterPid.getF());
            telemetry.addData("KI", "%.6f", shooterPid.getI());
            telemetry.addData("KP", "%.6f", shooterPid.getP());
            telemetry.addData("RPM Last Target", robot.getShooter().getLastTargetRpm());
            telemetry.addData("RPM Target", robot.getShooter().getTargetRpm());
            telemetry.addData("RPM Current", robot.getShooter().getCurrentRpm());
            telemetry.addData("RPM Error", robot.getShooter().getCurrentRpm() - robot.getShooter().getTargetRpm());
            telemetry.addData("RAW Power", robot.getShooter().getShooterMotor1().getPower());
            telemetry.addData("Ticks 1", robot.getShooter().getShooterMotor1().getVelocity());
            telemetry.addData("Ticks 2", robot.getShooter().getShooterMotor2().getVelocity());
        });
    }
}
