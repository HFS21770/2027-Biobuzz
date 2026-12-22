package org.firstinspires.ftc.teamcode.robot;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.util.AutoAimConfig;
import org.firstinspires.ftc.teamcode.util.CameraCalibrationStore;
import org.firstinspires.ftc.teamcode.util.FieldCentricDrive;
import org.firstinspires.ftc.teamcode.util.FieldDrawer;
import org.firstinspires.ftc.teamcode.util.HiveColor;
import org.firstinspires.ftc.teamcode.util.PoseStorage;
import org.firstinspires.ftc.teamcode.util.pedro.Constants;

/**
 * The whole robot: creates all the parts in one place.
 *
 *   init():   robot = new HFSRobot(hardwareMap);
 *   start():  robot.start(HiveColor.RED, robot.savedStartPose());
 *   loop():   robot.firstDriver(gamepad1); robot.drive(gamepad1); robot.update();
 *   stop():   robot.stop();
 *
 * In an autonomous: robot.startAuto(HiveColor.RED, startPose) instead of start.
 */
public class HFSRobot {

    private static final double SLOW_DRIVE = 0.5; // drive power while the right bumper is held

    public final Follower follower;
    public final Intake intake;
    public final Shooter shooter;
    public final HFSLEDs leds;
    public final AprilTagSystem camera;
    public final HiveLocalizer localizer;
    public final AutoAim autoAim = new AutoAim();
    public final HFSCommands commands;
    private final FieldCentricDrive fieldDrive = new FieldCentricDrive();
    private boolean snapTriggerWasDown = false;
    /** Where savedStartPose() took the position from, for telemetry. */
    public String startPoseSource = "-";
    private final FieldDrawer fieldDrawer = new FieldDrawer();
    private HiveColor alliance = HiveColor.RED;
    // What the second driver turned on
    private boolean backupShooter = false, backupIntake = false, backupAim = false;
    private boolean backupIntakeWasUsed = false;
    private boolean secondHoldsStopper = false;

    public HFSRobot(HardwareMap hardwareMap) {
        follower = Constants.create(hardwareMap);
        intake = new Intake(hardwareMap);
        leds = intake.leds; // the intake shows the stopper on it
        shooter = new Shooter(hardwareMap);
        CameraCalibrationStore.load(); // before the camera
        camera = new AprilTagSystem(hardwareMap);
        localizer = new HiveLocalizer(follower);
        commands = new HFSCommands(shooter, autoAim, intake, follower, localizer, camera);
    }

    /** Call once in start(). */
    public void start(HiveColor alliance, Pose startPose) {
        this.alliance = alliance;
        commands.start(alliance, startPose);
        // "Forward" is away from the audience wall (the start heading), for both
        // alliances, like in the original AutoAimTeleOp
        fieldDrive.setForwardHeading(Math.toRadians(AutoAimConfig.startHeadingDeg));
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
        startPoseSource = "memory (the last OpMode)";
        if (PoseStorage.fieldPose == null) {
            PoseStorage.fieldPose = PoseStorage.load();
            startPoseSource = "file (the end of the last autonomous)";
        }
        if (PoseStorage.fieldPose == null) {
            startPoseSource = "DEFAULT (0, 0): nothing was saved";
            return defaultStartPose();
        }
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

    /** Field-centric driving with the sticks (right bumper = slow). Call after the buttons. */
    public void drive(Gamepad gamepad) {
        double speed = gamepad.right_bumper ? SLOW_DRIVE : 1.0;
        DrivePowers drive = fieldDrive.drive(-gamepad.left_stick_x, gamepad.left_stick_y,
                gamepad.right_stick_x, localizer.getPose().heading(), speed);
        // while aiming, the aim command turns the robot and uses these to drive
        // Field-centric off: forward is where the robot faces
        if (!fieldDrive.isEnabled()) {
            drive = new DrivePowers(-gamepad.left_stick_y * speed, -gamepad.left_stick_x * speed, drive.turn());
        }
        commands.setSticks(drive.forward(), drive.strafe());
        if (!commands.aim.isScheduled()) {
            double turn = drive.turn();
            if (backupAim) { // the second driver's aim, without a command
                Double aimTurn = autoAim.turn(true, follower, localizer, localizer.getPose(),
                        drive.forward(), drive.strafe());
                if (aimTurn != null) turn = aimTurn;
            }
            follower.manual(drive.forward(), drive.strafe(), turn);
        }
    }

    /**
     * First driver (gamepad1). Call it at the start of the loop, before drive().
     *
     *   Y (triangle)        - shoot and aim together, on / off
     *   A (cross)           - collecting on / off
     *   B (circle, hold)    - reverse intake
     *   Left trigger (hold) - open the stopper when the shooter is at speed (LED green; closed = red)
     *   D-pad up / down     - shooter RPM +/-
     *   D-pad left / right  - aim a bit left / right
     *   Back                - reset the aim offset
     *   Right bumper (hold) - slow driving (see drive)
     */
    public void firstDriver(Gamepad driver) {
        // Y: shoot and aim together, on / off
        if (driver.yWasPressed()) {
            if (commands.shoot.isScheduled()) {
                commands.shoot.cancel();
                commands.aim.cancel();
            } else {
                commands.shoot.schedule();
                commands.aim.schedule();
            }
        }

        // A: collecting on / off
        if (driver.aWasPressed()) {
            if (commands.collect.isScheduled()) commands.collect.cancel();
            else commands.collect.schedule();
        }

        // Left trigger (hold): open the stopper when the shooter is at speed (LED green;
        // closed = red). The second driver opens it without this check (see secondDriver),
        // and it is not closed while the second driver holds it open.
        boolean ready = commands.shoot.isScheduled() && commands.isAtSpeed();
        if (driver.left_trigger > 0.5 && ready) {
            commands.openStopper.schedule();
        } else if (driver.left_trigger <= 0.5 && !secondHoldsStopper) {
            intake.stopperClose();
        }

        // B (hold): reverse intake
        if (driver.bWasPressed()) commands.reverseIntake.schedule();
        if (driver.bWasReleased()) commands.reverseIntake.cancel();

        // D-pad up / down: shooter RPM. Left / right: aim. Back: reset the aim
        if (driver.dpadUpWasPressed()) commands.changeRPM(AutoAimConfig.rpmStep);
        if (driver.dpadDownWasPressed()) commands.changeRPM(-AutoAimConfig.rpmStep);
        if (driver.dpadLeftWasPressed()) commands.changeAim(AutoAimConfig.aimOffsetStepDeg);
        if (driver.dpadRightWasPressed()) commands.changeAim(-AutoAimConfig.aimOffsetStepDeg);
        if (driver.backWasPressed()) commands.resetAim();
    }

    /**
     * Second driver (gamepad2): the backup for when the automation is wrong. It runs
     * the systems DIRECTLY, without Ivy commands. Call it after update(), so it has the
     * last word. The shooter, stopper and intake here do not need the camera.
     *
     *   Y (triangle)        - MANUAL shooter on / off: AutoAimConfig.backupRPM, not by
     *                         distance. Also takes over the first driver's shooting RPM
     *   X (square)          - auto-aim on / off (also stops the first driver's aim, who then turns by hand)
     *   A (cross)           - intake on / off
     *   B (circle, hold)    - reverse intake
     *   Left trigger (hold) - open the stopper (no speed check)
     *   D-pad up / down     - shooter RPM +/-
     *   D-pad left / right  - aim a bit left / right
     *   Back                - reset both offsets
     *   Right trigger       - set the position from the camera (stand still)
     *   Right bumper        - field-centric on / off
     *   Left stick click    - the direction the robot faces now = forward
     *   Options             - EMERGENCY STOP (all systems, not the driving)
     */
    public void secondDriver(Gamepad gamepad) {
        if (gamepad.optionsWasPressed()) {
            emergencyStop();
            gamepad.rumble(500);
        }

        // ---------- Shooter ----------
        if (gamepad.yWasPressed()) {
            backupShooter = !backupShooter;
            if (!backupShooter) {
                commands.fixedRPM = null; // back to the RPM by distance
                if (!commands.shoot.isScheduled()) shooter.stopShooter();
            }
        }
        if (backupShooter) commands.fixedRPM = AutoAimConfig.backupRPM; // plus the D-pad
        if (backupShooter && !commands.shoot.isScheduled()) {
            shooter.setRPM(commands.getTargetRPM());
        }

        // ---------- Intake ----------
        if (gamepad.aWasPressed()) backupIntake = !backupIntake;
        boolean reverse = gamepad.b;
        boolean intakeUsed = reverse || (backupIntake && !commands.reverseIntake.isScheduled());
        if (reverse) {
            intake.reversIntake();
        } else if (intakeUsed) {
            intake.startIntake();
        } else if (backupIntakeWasUsed) {
            // just released: go back to what the first driver asked for
            if (commands.reverseIntake.isScheduled()) intake.reversIntake();
            else if (commands.collect.isScheduled() || commands.shoot.isScheduled()) intake.startIntake();
            else intake.stopIntake();
        }
        backupIntakeWasUsed = intakeUsed;

        // ---------- Stopper (the TeleOp closes it when released) ----------
        secondHoldsStopper = gamepad.left_trigger > 0.5;
        if (secondHoldsStopper) intake.stopperOpen();

        // ---------- Aim (drive() does the turning) ----------
        if (gamepad.xWasPressed()) {
            if (commands.aim.isScheduled() || backupAim) stopAim();
            else backupAim = true;
        }

        // ---------- Settings ----------
        if (gamepad.dpadUpWasPressed()) commands.changeRPM(AutoAimConfig.rpmStep);
        if (gamepad.dpadDownWasPressed()) commands.changeRPM(-AutoAimConfig.rpmStep);
        if (gamepad.dpadLeftWasPressed()) commands.changeAim(AutoAimConfig.aimOffsetStepDeg);
        if (gamepad.dpadRightWasPressed()) commands.changeAim(-AutoAimConfig.aimOffsetStepDeg);
        if (gamepad.backWasPressed()) {
            commands.resetAim();
            commands.resetRPM();
        }

        boolean trigger = gamepad.right_trigger > 0.5;
        if (trigger && !snapTriggerWasDown) commands.snapPosition();
        snapTriggerWasDown = trigger;

        if (gamepad.rightBumperWasPressed()) {
            fieldDrive.toggle();
            gamepad.rumbleBlips(fieldDrive.isEnabled() ? 2 : 1); // 2 = field-centric
        }
        if (gamepad.leftStickButtonWasPressed()) {
            fieldDrive.setForwardHeading(localizer.getPose().heading());
        }
    }

    /**
     * Cancels every command and stops the shooter, intake and aim; closes the
     * stopper. The first driver can keep driving, and turn things on again.
     */
    public void emergencyStop() {
        commands.shoot.cancel();
        commands.collect.cancel();
        commands.openStopper.cancel();
        commands.reverseIntake.cancel();

        backupShooter = false;
        backupIntake = false;
        backupIntakeWasUsed = false;
        commands.fixedRPM = null;

        shooter.stopShooter();
        intake.stopIntake();
        intake.stopperClose();
        stopAim();
    }

    /** Turns off the auto-aim of both drivers. */
    private void stopAim() {
        commands.aim.cancel();
        backupAim = false;
        autoAim.turn(false, follower, localizer, localizer.getPose(), 0, 0);
    }

    /** Draws the robot and the aim on the Panels field. */
    public void draw() {
        fieldDrawer.draw(localizer.getPose(), alliance, autoAim);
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
