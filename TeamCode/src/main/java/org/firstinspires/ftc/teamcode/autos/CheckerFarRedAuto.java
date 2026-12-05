//Reminder: No pose factory rotation in red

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

@Autonomous(name = "Checker Far Red Auto", group = "RED")
public class CheckerFarRedAuto extends BioBuzzAutos
{
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(
            61.2425,
            FieldConstants.FIELD_Y_MAX - FieldConstants.ROBOT_CENTER_HEIGHT,
            90);
    private final Pose goShoot = poseFactory.of(46.75, 119, 110);
    private final Pose goShootControl1 = poseFactory.of(62.406, 123.6543, 0);
    private final Pose harvest = poseFactory.of(46.8796, 129.5, 90);
    private final Pose checkStart = poseFactory.of(46.8796, 129.5, 90);
    private final Pose check = poseFactory.of(46.86, 120.52, 110);
    private final Pose goParkForTrue = poseFactory.of(14.3175, 120.6879, -0.2633);
    private final Pose irrelevantPath = poseFactory.of(46.86, 120.52, 179.7367);
    private final Pose goShootOtherSide = poseFactory.of(46.7685, 15.7031, 62.07);
    private final Pose goShootOtherSideControl1 = poseFactory.of(79.6566, 77.7392, 0);
    private final Pose shootOtherSide = poseFactory.of(49.2259, 22.8459, -108.9849);
    private final Pose goParkForFalse = poseFactory.of(12.1649, 92.1592, -90.1016);
    private final Pose goParkForFalseControl1 = poseFactory.of(12.1079, 60.006, 0);

    public Path goShoot() {
        return Paths.curve(start, goShootControl1, goShoot).linear(start, goShoot);
    }

    public Path harvest() {
        return Paths.line(goShoot, harvest).tangent();
    }

    public Path check() {
        return Paths.line(checkStart, check).linear(checkStart, check);
    }

    public Path goParkForTrue() {
        return Paths.line(check, goParkForTrue).reverseTangent();
    }

    public Path irrelevantPath() {
        return Paths.line(goParkForTrue, irrelevantPath).reverseTangent();
    }

    public Path goShootOtherSide() {
        return Paths.curve(irrelevantPath, goShootOtherSideControl1, goShootOtherSide).reverseTangent();
    }

    public Path shootOtherSide() {
        return Paths.line(goShootOtherSide, shootOtherSide).reverseTangent();
    }

    public Path goParkForFalse() {
        return Paths.curve(shootOtherSide, goParkForFalseControl1, goParkForFalse).reverseTangent();
    }


    @Override
    public void initialize(){
        super.initialize();
        follower.setPose(start);
        jiggler = new JiggleFace(robot);
    }

    public double defaultDistance = 0;

    public JiggleFace jiggler;

    @Override
    public Command getAutoCommand() {
        return new SequentialCommandGroup(
                drive.followPathCmd(goShoot()), //Path goShoot
                waitForTagsCmd(10000),             //Wait 10 seconds
                new IfCommand(this::getTagSeen,
                        // Tags Seen == TRUE
                        new SequentialCommandGroup
                                (
                                        waitCmd(2000),
                                        shootSequenceCmd(defaultDistance),
                                        startHarvestingCmd(),
                                        drive.followPathCmd(harvest(),3000),
//                                        waitCmd(2000),
                                        jiggler.get(),
                                        drive.followPathCmd(check()),
                                        shootSequenceCmd(defaultDistance),
                                        stopHarvestingCmd(),
                                        drive.followPathCmd(goParkForTrue())
                                ),
                        // Tags Seen == FALSE
                        new SequentialCommandGroup
                                (
                                        drive.followPathCmd(goShootOtherSide()),
                                        drive.followPathCmd(shootOtherSide()),
                                        shootSequenceCmd(defaultDistance),
                                        drive.followPathCmd(goParkForFalse())
                                )
                )

        );
    }
}