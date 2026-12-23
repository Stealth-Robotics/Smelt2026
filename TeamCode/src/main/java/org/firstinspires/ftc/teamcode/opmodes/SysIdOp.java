package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.arcrobotics.ftclib.command.Command;
import com.arcrobotics.ftclib.command.RunCommand;
import com.arcrobotics.ftclib.controller.PIDFController;
import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.RobotSystem;
import org.stealthrobotics.library.opmodes.StealthOpMode;

import java.util.ArrayList;
import java.util.List;

@TeleOp(name = "Auto-tune Shooter PID", group = "Tests")
public class SysIdOp extends StealthOpMode {
    private GamepadEx operator;
    private RobotSystem robotSystem;

    private enum TuningState {
        IDLE, FF_SWEEP, P_TUNING, I_TUNING, D_TUNING, COMPLETED, ERROR
    }

    private TuningState currentState = TuningState.IDLE;
    private long lastUpdateTime = 0;

    // PIDF Parameters
    private double kf = 0.0;
    private double kp = 0.0;
    private double ki = 0.0;
    private double kd = 0.0;

    private static final double TARGET_RPM = 3000.0;
    private static final long STATE_DURATION_MS = 1500;

    // FF Sweep Data Collection
    private final List<Double> ffPowerHistory = new ArrayList<>();
    private final List<Double> ffRpmHistory = new ArrayList<>();
    private double ffPower = 0.0;
    private double ffStep = 0.1;

    // Oscillation & Stability Tracking
    private double lastError = 0.0;
    private int zeroCrossings = 0;
    private long lastOscillationTime = 0;

    @Override
    public void initialize() {
        StealthOpMode.telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        GamepadEx driver = new GamepadEx(gamepad1);
        operator = new GamepadEx(gamepad2);
        robotSystem = new RobotSystem(hardwareMap, driver, operator);
        configBindings();
        robotSystem.getShooter().setController(kp, ki, kd, kf);
        this.schedule(this.updateTuning());
    }

    private void configBindings() {
        //robotSystem.configDriverBindings();
        operator.getGamepadButton(GamepadKeys.Button.A).whenPressed(this::startAutoTune);
        operator.getGamepadButton(GamepadKeys.Button.B).whenPressed(this::stopTuning);
    }

    public void startAutoTune() {
        if (currentState != TuningState.IDLE) return;

        robotSystem.getShooter().setTuning(true);
        lastUpdateTime = System.currentTimeMillis();
        ffPower = 0.0;
        ffPowerHistory.clear();
        ffRpmHistory.clear();
        kp = 0.0;
        ki = 0.0;
        kd = 0.0;
        kf = 0.0;

        robotSystem.getShooter().setController(kp, ki, kd, kf);
        currentState = TuningState.FF_SWEEP;
        telemetry.addData("Tuning Status", "Starting FF Sweep...");
    }

    public void stopTuning() {
        currentState = TuningState.IDLE;
        robotSystem.getShooter().stopTune();
        robotSystem.getShooter().setController(0, 0, 0, 0);
        telemetry.addData("Tuning Status", "Tuning Stopped");
    }

    private Command updateTuning() {
        return new RunCommand(() -> {
            if (currentState == TuningState.IDLE || currentState == TuningState.COMPLETED || currentState == TuningState.ERROR) {
                return;
            }

            long currentTime = System.currentTimeMillis();
            if (currentTime - lastUpdateTime < STATE_DURATION_MS) {
                return;
            }

            lastUpdateTime = currentTime;

            double currentRpm = robotSystem.getShooter().getCurrentRpm();
            double currentError = TARGET_RPM - currentRpm;

            switch (currentState) {
                case FF_SWEEP:
                    runFFSweep();
                    break;
                case P_TUNING:
                    runPTuning(currentError);
                    break;
                case I_TUNING:
                    runITuning(currentError);
                    break;
                case D_TUNING:
                    runDTuning(currentError, currentTime);
                    break;
                default:
                    break;
            }

            lastError = currentError;
        });
    }

    private void runFFSweep() {
        // 1. Apply the current sweep power
        telemetry.addData("Tuning Status", "Running FF Sweep...");
        robotSystem.getShooter().setPower(ffPower);
        double rpm = Math.abs(robotSystem.getShooter().getCurrentRpm());

        // 2. Record data point if the motor is actually moving
        if (rpm > 10.0) {
            ffPowerHistory.add(ffPower);
            ffRpmHistory.add(rpm);
        }

        // 3. Check if we've reached the target (within a 10% buffer)
        // We want to stop once we are "close enough" to the target to have a valid kf
        // but before we blow past it.
        boolean reachedTarget = rpm >= (TARGET_RPM * 0.9) && rpm <= (TARGET_RPM * 1.1);

        if (ffPower < 1.0 && !reachedTarget) {
            // Continue ramping up
            ffPower += ffStep;
            if (ffPower > 1.0) ffPower = 1.0;
            telemetry.addData("Raw Power", "%.3f", ffPower);
        } else {
            // We either reached the target or ran out of power
            calculateKFFromRegression();
            robotSystem.getShooter().setPower(0);

            if (reachedTarget) {
                currentState = TuningState.P_TUNING;
            } else {
                // If we never reached target, we still calculate kf but warn the user
                currentState = TuningState.P_TUNING;
            }
        }
    }

    private void calculateKFFromRegression() {
        int n = ffPowerHistory.size();
        if (n < 2) {
            kf = 0;
            return;
        }

        double sumX = 0, sumY = 0, sumXY = 0, sumX2 = 0;
        for (int i = 0; i < n; i++) {
            double x = ffPowerHistory.get(i);
            double y = ffRpmHistory.get(i);
            sumX += x;
            sumY += y;
            sumXY += x * y;
            sumX2 += x * x;
        }

        double denominator = (n * sumX2 - sumX * sumX);
        if (Math.abs(denominator) < 1e-6) {
            kf = 0;
        } else {
            double slope = (n * sumXY - sumX * sumY) / denominator;
            kf = 1.0 / slope; // kf is the reciprocal of the slope (RPM/Power)
        }
    }

    private void runPTuning(double error) {
        kp += 0.001;
        robotSystem.getShooter().setController(kp, ki, kd, kf);
        robotSystem.getShooter().setTuneRpm(TARGET_RPM);
        if (Math.abs(error) < 200) {
            currentState = TuningState.I_TUNING;
        } else if (kp > 2.0) {
            currentState = TuningState.ERROR;
        }
    }

    private void runITuning(double error) {
        ki += 0.0001;
        robotSystem.getShooter().setController(kp, ki, kd, kf);
        robotSystem.getShooter().setTuneRpm(TARGET_RPM);
        if (Math.abs(error) < 50) {
            currentState = TuningState.D_TUNING;
        } else if (ki > 0.5) {
            currentState = TuningState.ERROR;
        }
    }

    private void runDTuning(double error, long currentTime) {
        kd += 0.0001;

        // 1. Detect Oscillation (Sign change in error)
        robotSystem.getShooter().setTuneRpm(TARGET_RPM);
        if (Math.signum(error) != Math.signum(lastError) && Math.abs(error) > 50) {
            zeroCrossings++;
            lastOscillationTime = currentTime;
        }

        // 2. If oscillating, increase KD to dampen it
        if (zeroCrossings > 0) {
            kd += 0.0005;
            zeroCrossings = 0; // Reset to look for the next crossing
        }

        robotSystem.getShooter().setController(kp, ki, kd, kf);

        // 3. Completion Logic
        // If we have gone 5 seconds without a sign change, the system is stable.
        boolean isStable = (currentTime - lastOscillationTime > 5000);

        if (isStable) {
            currentState = TuningState.COMPLETED;
        } else if (kd > 0.1) {
            // Safety cap: If we hit 0.1 and still oscillating, something is wrong.
            currentState = TuningState.ERROR;
        }
    }

    @Override
    public void printTelemetry() {
        PIDFController shooterPid = robotSystem.getShooter().getShooterPid();
        telemetry.addData("--- Tuning Status ---", currentState.toString());
        telemetry.addData("KP", "%.6f", kp);
        telemetry.addData("KI", "%.6f", ki);
        telemetry.addData("KD", "%.6f", kd);
        telemetry.addData("KF ", "%.6f", kf);

        telemetry.addData("Target RPM", TARGET_RPM);
        telemetry.addData("Current RPM", robotSystem.getShooter().getCurrentRpm());
        telemetry.addData("Error", robotSystem.getShooter().getCurrentRpm() - TARGET_RPM);
        telemetry.addData("Zero Crossings", zeroCrossings);
    }
}