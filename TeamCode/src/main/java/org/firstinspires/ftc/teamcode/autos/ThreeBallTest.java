package org.firstinspires.ftc.teamcode.autos;

import com.arcrobotics.ftclib.command.Command;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.tools.FieldConstants;
import org.stealthrobotics.library.commands.IfCommand;

@Autonomous(name = "Three Ball Test")
public class ThreeBallTest extends BioBuzzAutos
{
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(9, 110, 0);

    private final Pose shoot = poseFactory.of(32, 122, 130);

    public Path goToShoot() {
        return Paths.line(start, shoot).linear(start,shoot);
    }
    public Path park() {
        return Paths.line(shoot, start).linear(shoot,start);
    }


    @Override
    public void initialize(){
        super.initialize();
        follower.setPose(start);
    }

    @Override
    public Command getAutoCommand() {
        return new SequentialCommandGroup(
                drive.followPathCmd(goToShoot()),
                waitForTagsCmd(20000),
                new IfCommand(this::getTagSeen,
                        new SequentialCommandGroup(
                                waitCmd(1000),
                                shootSequenceCmd(),
                                drive.followPathCmd(park())
                        )

                )
        );
    }
}
