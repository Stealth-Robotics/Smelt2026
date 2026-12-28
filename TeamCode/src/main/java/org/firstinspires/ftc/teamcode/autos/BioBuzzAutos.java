package org.firstinspires.ftc.teamcode.autos;

import com.arcrobotics.ftclib.command.Command;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.command.WaitCommand;
import com.arcrobotics.ftclib.command.WaitUntilCommand;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.opmodes.BioBuzzOpMode;
import org.firstinspires.ftc.teamcode.subsystems.CameraSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.HarvesterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.tools.FieldConstants;
import org.firstinspires.ftc.teamcode.tools.PoseTracker;

public class BioBuzzAutos extends BioBuzzOpMode {

    protected static final Pose FIELD_CENTER = new Pose(FieldConstants.FIELD_X_MAX / 2, FieldConstants.FIELD_Y_MAX / 2);

    public Follower follower;

    public DriveSubsystem drive;

    public IntakeSubsystem intake;

    public ShooterSubsystem shooter;

    public CameraSubsystem camera;

    public HarvesterSubsystem harvester;

    private boolean tagSeen = false;

    @Override
    public void initialize() {
        super.initialize();

        follower = robot.getDrive().getFollower();
        shooter = robot.getShooter();
        drive = robot.getDrive();
        intake = robot.getIntake();
        camera = robot.getCamera();
        harvester = robot.getHarvesterSubsystem();

        PoseTracker.reset();
    }

    @Override
    public void whileWaitingToStart() {
        super.whileWaitingToStart();
    }

    private static final long SHOOT_WAIT_TIME = 2000;

    @Override
    public void opModeEnded() {
        super.opModeEnded();
    }

    @Override
    public void updateStorage() {
        PoseTracker.setPose(drive.getPose());
    }

    public Command shootSequenceCmd(){
        return drive.aimAtTargetCmd(1000)
                .andThen(shooter.shootWhenReadyCmd(SHOOT_WAIT_TIME));
    }

    public Command shootSequenceCmd(double distance){
        return shooter.shootWhenReadyCmd(SHOOT_WAIT_TIME, distance);
    }

    public Command waitCmd(long ms) {
        return new WaitCommand(ms);
    }

    protected boolean getTagSeen() {
        return tagSeen;
    }

    public Command waitForTagsCmd(long timeout) {
        return new WaitUntilCommand(()-> {
            tagSeen = camera.areTagsVisible();
            return tagSeen;
        }).withTimeout(timeout);
    }

    public Command startHarvestingCmd(){
        return new SequentialCommandGroup(
                harvester.harvDownCmd(),
                intake.startAutoIntakeCommand());
    }

    public Command stopHarvestingCmd(){
        return new SequentialCommandGroup(intake.stopAutoIntakeCommand(),
                harvester.harvUpCmd());
    }

}
