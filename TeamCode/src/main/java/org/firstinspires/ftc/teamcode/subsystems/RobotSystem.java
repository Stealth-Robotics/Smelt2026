package org.firstinspires.ftc.teamcode.subsystems;


import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.tools.Drawing;
import org.firstinspires.ftc.teamcode.tools.FieldConstants;
import org.firstinspires.ftc.teamcode.tools.LoopTimer;
import org.firstinspires.ftc.teamcode.tools.Pipeline;
import org.firstinspires.ftc.teamcode.tools.Targets;
import org.stealthrobotics.library.Alliance;
import org.stealthrobotics.library.StealthSubsystem;
import org.stealthrobotics.library.opmodes.StealthOpMode;


/**
 * The primary subsystem manager for the robot.
 * This class initializes all hardware subsystems and manages gamepad bindings for driver and operator.
 */
public class RobotSystem extends StealthSubsystem {
    /** Gamepad for the driver */
    private final GamepadEx driver;
    /** Gamepad for the operator */
    private final GamepadEx operator;
    private final IntakeSubsystem intakeSubsystem;
    private final ShooterSubsystem shooter;
    private final GateSubsystem gateSubsystem;
    private final HarvesterSubsystem harv;
    private final DriveSubsystem drive;
    private final CameraSubsystem camera;
    private final LightSubsystem light;

    //private final SlabSubsystem slabby;

    /** Telemetry for robot status information */
    private final Telemetry telemetry = StealthOpMode.telemetry;

    private static final ElapsedTime poseTimer = new ElapsedTime();

    private final LoopTimer loopTimer = new LoopTimer("Loop Time Total");
    private static final double POSE_TIMEOUT_MS = 5000;
    private boolean updatePose = false;


    /**
     * Initializes the robot system with the provided hardware map and gamepads.
     *
     * @param hardwareMap The hardware map provided by the OpMode.
     * @param driver The gamepad used by the driver.
     * @param operator The gamepad used by the operator.
     */
    public RobotSystem(HardwareMap hardwareMap, GamepadEx driver, GamepadEx operator) {
        // TODO: Only use for testing should be removed when not testing
        Drawing.init();
        
        camera = new CameraSubsystem(hardwareMap);
        drive = new DriveSubsystem(hardwareMap, this);
        intakeSubsystem = new IntakeSubsystem(hardwareMap);
        gateSubsystem = new GateSubsystem(hardwareMap);
        shooter = new ShooterSubsystem(hardwareMap, this);
        harv = new HarvesterSubsystem(hardwareMap);
        light = new LightSubsystem(hardwareMap);
        this.driver = driver;
        this.operator = operator;
    }

    public LightSubsystem getStick(){
        return light;
    }

    /**
     * Configures gamepad bindings for both the driver and the operator.
     */
    public void configureBindings() {
        configDriverBindings();
        configOperatorBindings();
    }

    /**
     * Driver bindings
     */
    public void configDriverBindings() {
        // --- Driver Controls ---
        drive.setDriver(driver);
        //setUpdatePose(true);
        // intake is analog left reverses and right intakes
        intakeSubsystem.setDefaultCommand(intakeSubsystem.runIntakeCommand(
                () -> driver.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER) - driver.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER)));

        // Reset the heading only
        driver.getGamepadButton(GamepadKeys.Button.Y).whenPressed(drive.resetHeadingCmd());

        driver.getGamepadButton(GamepadKeys.Button.RIGHT_STICK_BUTTON).whenPressed(drive.toggleHoldModeCmd());

        // Reset the position to the Scoring side corner wall
        driver.getGamepadButton(GamepadKeys.Button.DPAD_UP).whenPressed(drive.resetPositionCmd(false).andThen(runOnce(poseTimer::reset)));
        // Reset the position to the audience side corner wall
        driver.getGamepadButton(GamepadKeys.Button.DPAD_DOWN).whenPressed(drive.resetPositionCmd(true).andThen(runOnce(poseTimer::reset)));
        driver.getGamepadButton(GamepadKeys.Button.DPAD_RIGHT).whenPressed(drive.resetShootPoseCmd(true).andThen(runOnce(poseTimer::reset)));
        driver.getGamepadButton(GamepadKeys.Button.DPAD_LEFT).whenPressed(drive.resetShootPoseCmd(false).andThen(runOnce(poseTimer::reset)));

        driver.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER)
                .whenPressed(drive.setSlowMoCmd(true))
                .whenReleased(drive.setSlowMoCmd(false));

        driver.getGamepadButton(GamepadKeys.Button.A)
                .whenPressed(drive.setAutoAimCmd(true))
                .whenReleased(drive.setAutoAimCmd(false));

        driver.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER)
                .whenPressed(shooter.startShootCmd().alongWith(drive.setAutoAimCmd(true)))
                .whenReleased(shooter.stopShootCmd().alongWith(drive.setAutoAimCmd(false)));

        driver.getGamepadButton(GamepadKeys.Button.X)
                .whenPressed(shooter::toggleFloatPower);

        driver.getGamepadButton(GamepadKeys.Button.B).whenPressed(harv.harvToggleCmd());

    }

    /**
     * Operator bindings
     */
    public void configOperatorBindings() {
        // --- Operator Controls ---

        operator.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER)
                .whenPressed(shooter.toggleShotOverride());

        operator.getGamepadButton(GamepadKeys.Button.LEFT_STICK_BUTTON)
                        .whenPressed(shooter.toggleVelocityStop());

        operator.getGamepadButton(GamepadKeys.Button.DPAD_RIGHT).whenPressed(
                shooter.getHood().adjustAngleOverride(.01));

        operator.getGamepadButton(GamepadKeys.Button.DPAD_LEFT).whenPressed(
                shooter.getHood().adjustAngleOverride(-.01));

        operator.getGamepadButton(GamepadKeys.Button.A)
                .whenPressed(()->drive.setAutoAim(true)).whenReleased(() -> drive.setAutoAim(false));

        operator.getGamepadButton(GamepadKeys.Button.X).whenPressed(shooter::toggleFloatPower);

        operator.getGamepadButton(GamepadKeys.Button.Y)
                .whenPressed(shooter.getHood().resetAngleOverride().andThen(shooter.resetBoostRpmCmd()));

        operator.getGamepadButton(GamepadKeys.Button.DPAD_UP).whenPressed(shooter.adjustBoostRpmCmd(25));
        operator.getGamepadButton(GamepadKeys.Button.DPAD_DOWN).whenPressed(shooter.adjustBoostRpmCmd(-25));
        operator.getGamepadButton(GamepadKeys.Button.RIGHT_STICK_BUTTON).whenPressed(light::toggleLight);
        operator.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER).whenPressed(camera.toggleCamCmd());
    }

    @Override
    public void periodic(){
        loopTimer.update();
        drive.update();
        Pose drivePose = drive.getPose();
        // update the camera only once per loop
        camera.updateRobotOrientation(drivePose.heading());
        camera.update();

        // TODO: Panels drawing lib impacts loop time disable after testing
        draw(drivePose);

        updateCameraPipeline(drivePose);
        updateDrivePosition();

//        telemetry.addData("Alliance: ", Alliance.get());
//        telemetry.addData("Slow Motion", drive.isSlowMo());
//        telemetry.addData("Robot Centric", drive.isRobotCentric());
//        telemetry.addData("Hold Mode", drive.isHoldMode());
//        telemetry.addData("Position Updates", updatePose);
        telemetry.addData("Use Camera Aiming", camera.isCameraEnabled());
        telemetry.addData("Last Pose update", poseTimer.seconds());

    }

    /**
     * Enables or disables updating robot pose from AprilTags
     * @param update true for use tags otherwise false
     */
    public void setUpdatePose(boolean update) {
        this.updatePose = update;
    }

    public void togglePositionUpdates() {
        updatePose = !updatePose;
    }

    /**
     * Allows direct access to the gate servo
     * @return GateSubsystem
     */
    public GateSubsystem getGateSubsystem(){
        return gateSubsystem;
    }

    /**
     * Allows direct access to the HarvesterSubsystem
     * @return HarvesterSubsystem
     */
    public HarvesterSubsystem getHarvesterSubsystem(){
        return harv;
    }

    /** @return The drive subsystem */
    public DriveSubsystem getDrive() {
        return drive;
    }

    /** @return The camera subsystem */
    public CameraSubsystem getCamera() {
        return camera;
    }

    /** @return The shooter subsystem */
    public ShooterSubsystem getShooter() {
        return shooter;
    }

    /** @return The intake subsystem */
    public IntakeSubsystem getIntake() {
        return intakeSubsystem;
    }


    /**
     * Reads the Limelight 3D position and updates the robot's field position.
     */
    public void updateDrivePosition() {
        // First check if we should update
        if (!updatePose
                || !camera.isLastResultValid()
                || shooter.isShooting()
                || poseTimer.milliseconds() < POSE_TIMEOUT_MS) {
            return;
        }

        // Check if the robot is moving too much
        Velocity velocity = drive.getVelocity();
        double linearSpeed = Math.hypot(velocity.vx, velocity.vy); // inches per second
        double angularSpeed = Math.abs(velocity.omega);            // radians per second
        // TODO: determine thresholds for when the robot is considered "slow enough"
        final double maxLinearSpeed = 5.0;
        final double maxAngularSpeed = Math.toRadians(5);

        if (linearSpeed > maxLinearSpeed || angularSpeed > maxAngularSpeed) {
            return;
        }

        assert camera.getLastResult() != null;
        // TODO: decide to use MT2 or MT1 to update position
        Pose camPose = CameraSubsystem.toPedroPose(camera.getLastResult().getBotpose());
        // finally check if we have a good enough vision measurement to update with
        if (camera.isCamPoseValid(camPose)){
            drive.updatePosition(camPose);
            poseTimer.reset();
        }
    }

    /**
     * Updates the camera pipeline based on the robot's current pose.
     * Assumes the drive subsystem's follower is initialized.
     */
    public void updateCameraPipeline(Pose drivePose) {
        boolean isAudienceSide = drivePose.y() < FieldConstants.FIELD_Y_CENTER;
        Pipeline pipeline = Alliance.isBlue()
                ? (isAudienceSide ? Pipeline.BLUE_AUDIENCE : Pipeline.BLUE_SCORE)
                : (isAudienceSide ? Pipeline.RED_AUDIENCE : Pipeline.RED_SCORE);

        camera.setPipeline(pipeline);
    }

    private void draw(Pose drivePose) {
        try {
            LLResult result = camera.getLastResult();
            Pose mt1Pose = null;
            Pose mt2Pose = null;
            if (result != null && result.isValid()) {
               mt2Pose = CameraSubsystem.toPedroPose(result.getBotpose_MT2());
               mt1Pose = CameraSubsystem.toPedroPose(result.getBotpose());
               // TODO: TEMP !!!!!
                double mt1Dist = Targets.getDistanceToTag(mt1Pose);
                double mt2Dist = Targets.getDistanceToTag(mt2Pose);
                double botDist = Targets.getDistanceToTag(drive.getPose());
                telemetry.addData("Distances:", "mt1: %.2f, mt2 %.2f, Ta %.2f",
                       mt1Dist , mt2Dist, camera.getLastTaDistance());
                telemetry.addData("Deltas", "MT1 %.2f, MT2 %.2f",
                        mt1Dist - camera.getLastTaDistance(),
                        mt2Dist - camera.getLastTaDistance());
                telemetry.addData("Distance BOT", botDist);
            }

            Drawing.drawBlockRobot(drivePose, mt2Pose, mt1Pose);
            Drawing.sendPacket();
        } catch (Exception e) {
            throw new RuntimeException("Drawing failed " + e);
        }
    }

    private void drawFull() {
        LLResult result = camera.getLastResult();
        Pose mt2Pose = null;
        Pose mt1Pose = null;
        if (result != null && result.isValid()) {
            mt2Pose = CameraSubsystem.toPedroPose(result.getBotpose_MT2());
            mt1Pose = CameraSubsystem.toPedroPose(result.getBotpose());
        }

        Drawing.drawDebug(drive.getFollower(), mt2Pose, mt1Pose);
    }
}