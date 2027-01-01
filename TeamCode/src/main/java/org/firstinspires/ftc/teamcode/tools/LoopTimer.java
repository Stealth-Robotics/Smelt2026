package org.firstinspires.ftc.teamcode.tools;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.stealthrobotics.library.opmodes.StealthOpMode;

public class LoopTimer {
    private long startTime = System.nanoTime();
    private static final Telemetry telemetry = StealthOpMode.telemetry;
    private final String keyName;
    public LoopTimer(String key) {
        keyName = key;
    }

    public void update() {
        telemetry.addData(keyName, getTime());
        startTime = System.nanoTime();
    }

    public double getTime() {
        //makes it to milliseconds
        return Math.round((double) (System.nanoTime() - startTime) / 1000000);
    }

    public void reset() {
        startTime = System.nanoTime();
    }
}
