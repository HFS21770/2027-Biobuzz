package org.firstinspires.ftc.teamcode.RobotSystems;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Config.AutoAimConfig;
import org.firstinspires.ftc.teamcode.Config.CameraCalibrationStore;
import org.firstinspires.ftc.teamcode.Util.FieldCentricDrive;
import org.firstinspires.ftc.teamcode.Util.HiveColor;
import org.firstinspires.ftc.teamcode.Util.PoseStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * The whole robot: creates all the parts in one place.
 *
 *   init():   robot = new Robot(hardwareMap);
 *   start():  robot.start(HiveColor.RED, robot.savedStartPose());
 *   loop():   buttons with robot.commands, then robot.drive(gamepad1); robot.update();
 *   stop():   robot.stop();
 *
 * In an autonomous: robot.startAuto(HiveColor.RED, startPose) instead of start.
 */
public class Robot {

    public final Follower follower;
    public final Intake intake;
    public final Shooter shooter;
    public final Leds leds;
    public final AprilTagSystem camera;
    public final HiveLocalizer localizer;
    public final AutoAim autoAim = new AutoAim();
    public final Comands commands;
    private final FieldCentricDrive fieldDrive = new FieldCentricDrive();

    public Robot(HardwareMap hardwareMap) {
        follower = Constants.create(hardwareMap);
        intake = new Intake(hardwareMap);
        leds = intake.leds; // the intake shows the stopper on it
        shooter = new Shooter(hardwareMap);
        CameraCalibrationStore.load(); // before the camera
        camera = new AprilTagSystem(hardwareMap);
        localizer = new HiveLocalizer(follower);
        commands = new Comands(shooter, autoAim, intake, follower, localizer, camera);
    }

    /** Call once in start(). */
    public void start(HiveColor alliance, Pose startPose) {
        commands.start(alliance, startPose);
        // Field direction that is "away from the driver": 90 for red, 270 for blue
        fieldDrive.setForwardHeading(Math.toRadians(alliance == HiveColor.RED ? 90 : 270));
    }

    /** Call once in an autonomous: the paths are in field coordinates. */
    public void startAuto(HiveColor alliance, Pose startPose) {
        HiveField.setPedroIsField(true);
        start(alliance, startPose);
        follower.update();
        intake.stopperClose();
    }

    /** The default start spot: (0, 0), like the test OpModes. */
    public Pose defaultStartPose() {
        return new Pose(AutoAimConfig.startX, AutoAimConfig.startY,
                Math.toRadians(AutoAimConfig.startHeadingDeg));
    }

    /**
     * Where the robot was left; if nothing is in memory, where the last
     * autonomous ended; if there is none, the default start spot.
     */
    public Pose savedStartPose() {
        if (PoseStorage.fieldPose == null) PoseStorage.fieldPose = PoseStorage.load();
        if (PoseStorage.fieldPose == null) return defaultStartPose();
        return new Pose(HiveField.fieldToPedroX(PoseStorage.fieldPose.x()),
                HiveField.fieldToPedroY(PoseStorage.fieldPose.y()),
                PoseStorage.fieldPose.heading());
    }

    /** Remember the position for the next OpMode. */
    public void savePosition() {
        Pose pose = localizer.getPose();
        PoseStorage.fieldPose = new Pose(HiveField.pedroToFieldX(pose.x()),
                HiveField.pedroToFieldY(pose.y()), pose.heading());
    }

    /** Field-centric driving with the sticks. Call after the buttons. */
    public void drive(Gamepad gamepad) {
        DrivePowers drive = fieldDrive.drive(-gamepad.left_stick_x, gamepad.left_stick_y,
                gamepad.right_stick_x, localizer.getPose().heading(), 1.0);
        // while aiming, the aim command turns the robot and uses these to drive
        commands.setSticks(drive.forward(), drive.strafe());
        if (!commands.aim.isScheduled()) {
            follower.manual(drive.forward(), drive.strafe(), drive.turn());
        }
    }

    /** Runs the commands and moves the robot. Call at the end of every loop. */
    public void update() {
        commands.update();
    }

    /** Stops everything. */
    public void stop() {
        Scheduler.reset();
        shooter.stopShooter();
        intake.stopIntake();
        camera.stop();
    }
}
