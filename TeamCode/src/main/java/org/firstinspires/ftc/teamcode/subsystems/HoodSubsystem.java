package org.firstinspires.ftc.teamcode.subsystems;

import androidx.annotation.NonNull;

import com.arcrobotics.ftclib.command.Command;
import com.arcrobotics.ftclib.util.InterpLUT;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.tools.Trajectories;
import org.stealthrobotics.library.StealthSubsystem;
import org.stealthrobotics.library.opmodes.StealthOpMode;

public class HoodSubsystem extends StealthSubsystem {
    private final Servo hoodServo;

    // TODO:determine 0 position
    public static final double MIN_POSITION = 0;
    //Pos    Deg
    // 0.04 - 0
    // 0.10 - 3.3
    // 0.20 - 8.7
    // 0.30 - 14.3
    // 0.40 - 19.5
    // 0.50 - 24.6
    // 0.599 - 29.3
    public static final double MAX_POSITION = .599;

    private InterpLUT rangeToHoodAngle;
    public static final double MIN_DISTANCE = 30;
    public static final double MAX_DISTANCE = 100;
    public double angleOverride = 0;
    private static final double DEFAULT_POSITION = 0.5;

    public void resetHoodAngle(){
        this.angleOverride = DEFAULT_POSITION;
    }
    public HoodSubsystem(HardwareMap map) {
        hoodServo = map.get(Servo.class, "hoodServo");
        hoodServo.setPosition(DEFAULT_POSITION);
        rangeToHoodAngle= Trajectories.createHoodTable();
    }
    @Override

    public void periodic()
    {
        if (angleOverride != 0) {
            StealthOpMode.telemetry.addData("Manual Angle Hood", "%.2f", angleOverride);
        }
    }

    /**
     * Gets the current angle of the hood by converting the servo position to an angle.
     * @return The current angle of the hood in degrees.
     */
    public double getAngle (){
        double x = hoodServo.getPosition();
        double x2 = x * x;
        double x3 = x2 * x;
        // y = -2.155805 + 53.68261 *x +  8.006494*x^2 - 16.64962*x^3
        return -2.155805 + 53.68261 * x + 8.006494 * x2 - 16.64962 * x3;
    }

    /**
     * Gets the position of the hood by converting the angle to a servo position.
     * @param x The angle of the hood in degrees.
     * @return The position of the hood as a servo position.
     */
    public double degreesToPosition (double x) {
        double x2 = x * x;
        double x3 = x2 * x;
        //  y = 0.03982093 + 0.01858484*x - 0.00005722867*x^2 + 0.00000253604*x^3
        return 0.03982093 + 0.01858484 * x - 0.00005722867 * x2 + 0.00000253604 * x3;
    }

    /**
     * Sets the position of the hood servo.
     * @param pos The position of the hood as a servo position.
     */
    public void setPosition(double pos) {
        pos += angleOverride;
        pos = Range.clip(pos, MIN_POSITION, MAX_POSITION);
        hoodServo.setPosition(pos);
    }

    public void setHoodAngle(double distance) {
        double angle = getHoodAngleFromRange(distance);

        setPosition(degreesToPosition(angle));
    }

    // Gets the raw servo Caution should be used with this.
    public Servo getServo() {
        return hoodServo;
    }

    private double getHoodAngleFromRange(double distance) {
        if (distance == 0) {
            return 0;
        }

        double dist = Range.clip(distance, MIN_DISTANCE, MAX_DISTANCE);
        return rangeToHoodAngle.get(dist);
    }

    // This will just return whatever hangle was requested by setPosition
    public double getPosition() {
        return hoodServo.getPosition();
    }

    public void setAngleOverride(double angle) {
        angleOverride = angle;
    }

    public Command adjustAngleOverride(double amount) {

        return runOnce(() -> angleOverride += amount);
    }

    public Command resetAngleOverride() {

        return runOnce(() ->angleOverride = 0);
    }
    public double getAngleOverride() {
        return angleOverride;
    }

}
