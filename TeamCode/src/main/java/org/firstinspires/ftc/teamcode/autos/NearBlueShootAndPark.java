package org.firstinspires.ftc.teamcode.autos;

import static org.firstinspires.ftc.teamcode.autos.BioBuzzAutos.FIELD_CENTER;

import com.arcrobotics.ftclib.command.Command;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.tools.FieldConstants;
import org.stealthrobotics.library.commands.IfCommand;

@Autonomous(name = "Near Blue Shoot N Park", group = "BLUE")
public class NearBlueShootAndPark extends BioBuzzAutos{

    private final PoseFactory poseFactory = PoseFactory.degrees()
    .rotateAround(FIELD_CENTER, 180);

    private final Pose start = poseFactory.of(
                    30.75,
                    FieldConstants.FIELD_Y_MAX - FieldConstants.ROBOT_CENTER_X, 90);

    private final Pose moveToShoot = poseFactory.of(30.8, 128.2, 120);
    private final Pose parkFar = poseFactory.of(13.75, 124.75, 11.4391);

    private final Pose parkNear = poseFactory.of(15.75, 90.75, 3.0128);
    private final Pose parkNearControl1 = poseFactory.of(34.75, 91.75, 0);

    public Path moveToShoot() {
        return Paths.line(start, moveToShoot).linear(start, moveToShoot);
    }

    public Path parkFar() {
        return Paths.line(moveToShoot, parkFar).reverseTangent();
    }

    public Path parkNear() {
        return Paths.curve(moveToShoot, parkNearControl1, parkNear).reverseTangent();
    }

    @Override
    public void initialize()
    {
        super.initialize();
        follower.setPose(start);
    }

    @Override
    public Command getAutoCommand() {
        return new SequentialCommandGroup(
                drive.followPathCmd(moveToShoot()),
                waitForTagsCmd(20000),
                new IfCommand(this::getTagSeen,
                        // true
                        new SequentialCommandGroup(
                                waitCmd(4000),
                                shootSequenceCmd())
                ),
                // else
                drive.followPathCmd(parkNear())
        );
    }
}
