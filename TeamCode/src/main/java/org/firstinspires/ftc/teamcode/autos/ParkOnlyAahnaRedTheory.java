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

    private final Pose start = poseFactory.of(8.0166, 81.5065, 180);
    private final Pose parkItBruh = poseFactory.of(10.3439, 121.421, 180);
    private final Pose parkItBruhControl1 = poseFactory.of(24.3862, 110.31, 0);

    public Path parkItBruh() {
        return Paths.curve(start, parkItBruhControl1, parkItBruh).linear(start, parkItBruh);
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