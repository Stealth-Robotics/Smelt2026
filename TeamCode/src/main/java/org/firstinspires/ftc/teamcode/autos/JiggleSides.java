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
main/orig jiggle code, oriented for the near red & far blue auto
however, the HanSolos need both.
 */
public class JiggleSides {
    RobotSystem robot;
    public JiggleSides(RobotSystem robot) {
        this.robot = robot;
        this.poseFactory = Alliance.isBlue() ?
                PoseFactory.degrees()
                        .rotateAround(FIELD_CENTER, 180) :
                PoseFactory.degrees();

        start = poseFactory.of(12, 47, 180);
        jiggle1 = poseFactory.of(13, 47, 180);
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

    public Command getJiggle() {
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
