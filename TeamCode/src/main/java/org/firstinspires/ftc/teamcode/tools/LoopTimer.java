package org.firstinspires.ftc.teamcode.tools;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.stealthrobotics.library.opmodes.StealthOpMode;

public class LoopTimer {
    private long startTime = System.nanoTime();
    private static final Telemetry telemetry = StealthOpMode.telemetry;

    public void update() {
        telemetry.addData("Time since last update: ","%.3f",getTime());
        startTime = System.nanoTime();
    }

    public double getTime() {
        //makes it to milliseconds
        return (double) (System.nanoTime() - startTime) / 1000000;
    }
}
