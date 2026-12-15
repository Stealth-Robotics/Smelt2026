package org.firstinspires.ftc.teamcode.autos;

import static org.firstinspires.ftc.teamcode.autos.BioBuzzAutos.FIELD_CENTER;

import com.arcrobotics.ftclib.command.Command;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.command.WaitCommand;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RobotSystem;
import org.stealthrobotics.library.Alliance;

/*
same as jiggle sides, the x & y values are just oriented for the near blue & far red auto.
however, the HanSolos need both.
 */
public class JiggleFace {
    RobotSystem robot;
    public JiggleFace(RobotSystem robot)
    {
        this.robot = robot;
        this.poseFactory = Alliance.isBlue() ?
                PoseFactory.degrees()
                        .rotateAround(FIELD_CENTER, 180) :
                PoseFactory.degrees();
        start = this.poseFactory.of(46.8796, 129.5, 90);
        jiggle1 = this.poseFactory.of(46.8796, 130.5, 90);
    }

    private final PoseFactory poseFactory;
    private final Pose start;
    private final Pose jiggle1;

    public Path jiggle1() {
        return Paths.line(start, jiggle1).linear(start, jiggle1);
    }

    public Path jiggle2() {
        return Paths.line(jiggle1, start).linear(jiggle1, start);
    }

    public Command get() {
        DriveSubsystem drive = robot.getDrive();
        return new SequentialCommandGroup(
                new WaitCommand(100),
                drive.followPathCmd(jiggle1(), 500, false),
                drive.followPathCmd(jiggle2(), 500, false),
                new WaitCommand(100),
                drive.followPathCmd(jiggle1(), 500, false),
                drive.followPathCmd(jiggle2(), 500, false),
                new WaitCommand(100)
        );



    }

}
