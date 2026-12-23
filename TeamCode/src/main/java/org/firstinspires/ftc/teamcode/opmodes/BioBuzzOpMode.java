package org.firstinspires.ftc.teamcode.opmodes;

import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;

import org.firstinspires.ftc.teamcode.subsystems.RobotSystem;
import org.firstinspires.ftc.teamcode.tools.Drawing;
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
    }
}
