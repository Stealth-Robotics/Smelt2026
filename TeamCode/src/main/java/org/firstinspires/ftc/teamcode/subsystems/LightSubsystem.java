package org.firstinspires.ftc.teamcode.subsystems;

import android.graphics.Color;

import com.qualcomm.hardware.sparkfun.SparkFunLEDStick;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.stealthrobotics.library.StealthSubsystem;

public class LightSubsystem extends StealthSubsystem {
    private final SparkFunLEDStick niftyLed;

    private enum Mode {OFF, WHITE, CYLON}

    private static final double GAP_MS = 50;
    private static final int FIRST = 0, LAST = FIRST + 9;

    private final ElapsedTime ledTimer = new ElapsedTime();
    private Mode mode = Mode.OFF, shownMode = null;
    private int target = 0, sentBrightness = -1;
    private int eye, dir, eraseAt = -1;

    public void setNiftyLed(int brightness) {
        request(Mode.WHITE, brightness);
    }

    public void setCylonLed(int brightness) {
        request(Mode.CYLON, brightness);
    }

    public void setOffNiftyLed() {
        request(Mode.OFF, 0);
    }

    private void request(Mode wanted, int brightness) {
        target = Range.clip(brightness, 0, 31);
        mode = target > 0 ? wanted : Mode.OFF;
        if (mode == Mode.OFF) {
            niftyLed.turnAllOff();
        }
    }


    public LightSubsystem(HardwareMap hardwareMap) {
        niftyLed = hardwareMap.get(SparkFunLEDStick.class, "qwiicLed");
        niftyLed.initialize();
        ledTimer.reset();
    }


    public void toggleLight() {
        if (mode != Mode.OFF) {
            setOffNiftyLed();
        } else {
            setNiftyLed(31);
        }
    }

    @Override
    public void periodic() {
        if (ledTimer.milliseconds() < GAP_MS) return;

        if (mode != Mode.OFF && target != sentBrightness) {
            niftyLed.setBrightness(target);
            sentBrightness = target;
        } else if (mode != shownMode) {
            if (mode == Mode.WHITE) {
                niftyLed.setColor(Color.WHITE);
            }
            else {
                niftyLed.turnAllOff(); // OFF, or blank before Cylon
            }

            shownMode = mode;
            eye = FIRST - 1;
            dir = 1;
            eraseAt = -1;
        } else if (mode == Mode.CYLON) {
            if (eraseAt >= 0) { // clear the previous spot
                niftyLed.setColor(eraseAt, Color.BLACK);
                eraseAt = -1;
            } else { // move the eye
                if (eye >= LAST) dir = -1;
                else if (eye <= FIRST) dir = 1;
                int old = eye;
                eye += dir;
                niftyLed.setColor(eye, Color.RED);
                eraseAt = old >= FIRST ? old : -1;
            }
        } else {
            return;
        }

        ledTimer.reset();
    }
}

