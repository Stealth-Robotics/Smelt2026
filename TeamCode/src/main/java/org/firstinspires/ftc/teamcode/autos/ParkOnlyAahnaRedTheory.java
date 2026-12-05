//Reminder: No pose factory rotation in red

package org.firstinspires.ftc.teamcode.autos;

import com.arcrobotics.ftclib.command.Command;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Park Only Aahna Red Theory", group = "RED")
public class ParkOnlyAahnaRedTheory extends BioBuzzAutos {
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(8.2208, 78.1374, 90);
    private final Pose parkItBruh = poseFactory.of(8.2, 96, 180);

    public Path parkItBruh() {
        return Paths.line(start, parkItBruh).linear(start, parkItBruh);
    }

    @Override
    public void initialize() {
        super.initialize();
        follower.setPose(start);
        jiggler = new JiggleSides(robot);
    }

    public JiggleSides jiggler;

    @Override
    public Command getAutoCommand() {
        return new SequentialCommandGroup(
                drive.followPathCmd(parkItBruh())
        );
    }
}