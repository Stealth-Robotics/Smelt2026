package org.firstinspires.ftc.teamcode.autos;

import com.arcrobotics.ftclib.command.Command;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.command.WaitCommand;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RobotSystem;

public class JiggleFace {

    RobotSystem robot;

    public JiggleFace(PoseFactory poseFactory, RobotSystem robot) {
        this.poseFactory = poseFactory;
        start = poseFactory.of(47, 12, 180);
        jiggle1 = poseFactory.of(47, 13, 180);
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

    public Command getJiggleFace() {
        DriveSubsystem drive = robot.getDrive();
        return new SequentialCommandGroup(
                new WaitCommand(500),
                drive.followPathCmd(jiggle1(), 500, false),
                drive.followPathCmd(jiggle2(), 500, false),
                new WaitCommand(500)
        );



    }

}
