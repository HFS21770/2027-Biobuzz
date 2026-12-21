package org.firstinspires.ftc.teamcode.robot;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.util.AutoAimConfig;
import org.firstinspires.ftc.teamcode.robot.AprilTagSystem.CellChoice;
import org.firstinspires.ftc.teamcode.robot.AprilTagSystem.HiveTarget;
import org.firstinspires.ftc.teamcode.util.HiveColor;
import org.firstinspires.ftc.teamcode.util.ShotDistance;

/**
 * Ivy commands for the robot (https://pedropathing.com/docs/ivy).
 *
 * How to use in an OpMode:
 *   init():   commands = new HFSCommands(shooter, autoAim, intake, follower, localizer, aprilTag);
 *   start():  commands.start(HiveColor.RED, startPose);
 *   loop():   if (gamepad1.a && !previous.a) commands.collect.schedule();
 *             commands.update();   // must be called every loop
 *
 * Start: commands.shoot.schedule();  Stop: commands.shoot.cancel();
 * Running now? commands.shoot.isScheduled()
 *
 * Commands that use the same part replace each other: the new one cancels the old one.
 */
public class HFSCommands {
    Shooter shooter;
    AutoAim autoAim;
    Intake intake;
    Follower follower;
    HiveLocalizer localizer;
    AprilTagSystem aprilTag;

    // All the commands, ready to use: commands.collect.schedule();
    public final Command shoot, aim, openStopper, collect, reverseIntake;

    private boolean wasAtSpeed = false;

    private HiveColor alliance = HiveColor.RED;
    private final ShotDistance shotDistance = new ShotDistance();
    private double targetRPM = AutoAimConfig.shooterRPM;
    private double rpmOffset = 0;       // driver correction, added to the RPM
    private double aimOffsetDeg = 0;    // driver correction, added to the aim
    private boolean snapRequested = false;
    private CellChoice cellChoice = CellChoice.AUTO;
    /** Shot distance (inches) to use until the CELL has been seen. null = use the default RPM. */
    public Double defaultDistanceIn = null;
    /** If not null, the RPM is this value (plus the D-pad offset) and not from the distance. */
    public Double fixedRPM = null;
    private double stickForward = 0, stickStrafe = 0; // driving while aiming

    public HFSCommands(Shooter shooter, AutoAim autoAim, Intake intake,
                   Follower follower, HiveLocalizer localizer, AprilTagSystem aprilTag){
        this.shooter = shooter;
        this.intake = intake;
        this.autoAim = autoAim;
        this.follower = follower;
        this.localizer = localizer;
        this.aprilTag = aprilTag;

        shoot = shoot();
        aim = aim();
        openStopper = openStopper();
        collect = collect();
        reverseIntake = reverseIntake();
    }

    /** Call once when the OpMode starts. */
    public void start(HiveColor alliance, Pose startPose) {
        this.alliance = alliance;
        Scheduler.reset(); // drop commands left over from the previous OpMode
        localizer.reset(startPose);
        autoAim.reset(alliance);
    }

    /** Camera, position, aim and the running commands. Call every loop. */
    public void update() {
        aprilTag.update();
        HiveTarget target = aprilTag.getCell(alliance, cellChoice);

        double cellY = target != null ? HiveField.cellY(target.audienceSide) : 0;
        localizer.update(target, HiveField.cellX(alliance), cellY, snapRequested);
        snapRequested = false;
        Pose pose = localizer.getPose();

        autoAim.update(target, alliance, pose, localizer.isLocked(),
                AutoAimConfig.txOffsetDeg + aimOffsetDeg, follower.velocity().omega);

        // RPM for the robot's distance from the CELL
        Double distance = shotDistance.update(target, autoAim, pose);
        if (distance == null) distance = defaultDistanceIn;
        targetRPM = AutoAimConfig.rpmByDistance && distance != null
                ? Shooter.rpmForDistance(distance)
                : AutoAimConfig.shooterRPM;
        if (fixedRPM != null) targetRPM = fixedRPM;
        targetRPM = Math.max(0, targetRPM + rpmOffset);

        Scheduler.execute();
        follower.update();
        localizer.recordPose();
    }

    // ==================== Commands ====================

    /**
     * Shooter at the RPM for the current distance, and the intake running.
     * Runs until cancelled. It does not open the stopper (see openStopper).
     */
    public Command shoot() {
        return Command.build()
                .setStart(() -> intake.startIntake())
                .setExecute(() -> shooter.setRPM(targetRPM))
                .setEnd(endCondition -> {
                    shooter.stopShooter();
                    intake.stopIntake();
                    intake.stopperClose();
                })
                .requiring(shooter, intake.intakeMotor);
    }

    /**
     * Keeps the shooter facing the CELL until cancelled. It only controls the
     * turning; the robot keeps driving with the values from setSticks.
     * If the robot is pushed, it turns back toward the CELL.
     */
    public Command aim() {
        return Command.build()
                .setExecute(() -> {
                    Double turn = autoAim.turn(true, follower, localizer, localizer.getPose(), stickForward, stickStrafe);
                    follower.manual(stickForward, stickStrafe, turn != null ? turn : 0);
                })
                .setEnd(endCondition -> {
                    autoAim.turn(false, follower, localizer, localizer.getPose(), 0, 0);
                    follower.manual(0, 0, 0);
                })
                .requiring(follower);
    }

    /** Opens the stopper (lets the balls into the shooter) and finishes right away. */
    public Command openStopper() {
        return instant(() -> intake.stopperOpen())
                .requiring(intake.stopper);
    }

    /** Collecting: stopper closed, intake running. Runs until cancelled. */
    public Command collect() {
        return Command.build()
                .setStart(() -> {
                    intake.stopperClose();
                    intake.startIntake();
                })
                .setEnd(endCondition -> intake.stopIntake())
                .requiring(intake.intakeMotor, intake.stopper);
    }

    /** Intake backwards. Runs until cancelled. */
    public Command reverseIntake() {
        return Command.build()
                .setStart(() -> intake.reversIntake())
                .setEnd(endCondition -> intake.stopIntake())
                .requiring(intake.intakeMotor);
    }

    /**
     * Rumbles the gamepad once each time the shooter gets to speed. It uses no
     * robot part, so it runs together with the others. Schedule it once, in
     * start(), after commands.start(...).
     */
    public Command rumbleAtSpeed(Gamepad gamepad) {
        return Command.build()
                .setStart(() -> wasAtSpeed = false)
                .setExecute(() -> {
                    boolean atSpeed = shoot.isScheduled() && isAtSpeed();
                    if (atSpeed && !wasAtSpeed) {
                        gamepad.rumble(AutoAimConfig.atSpeedRumblePower,
                                AutoAimConfig.atSpeedRumblePower,
                                AutoAimConfig.atSpeedRumbleMs);
                    }
                    wasAtSpeed = atSpeed;
                });
    }

    // ==================== Driver input ====================

    /** The driver's forward / strafe, used while aim() is running. */
    public void setSticks(double forward, double strafe) {
        stickForward = forward;
        stickStrafe = strafe;
    }

    public void changeRPM(double change) { rpmOffset += change; }

    public void changeAim(double changeDeg) { aimOffsetDeg += changeDeg; }

    public void resetAim() { aimOffsetDeg = 0; }

    public void resetRPM() { rpmOffset = 0; }

    /** Which CELL to lock: auto / audience / far. */
    public void cycleCell() {
        cellChoice = cellChoice == CellChoice.AUTO ? CellChoice.AUDIENCE
                : cellChoice == CellChoice.AUDIENCE ? CellChoice.FAR : CellChoice.AUTO;
    }

    /** Which CELL to lock: AUTO, AUDIENCE or FAR. */
    public void setCell(CellChoice choice) { cellChoice = choice; }

    public CellChoice getCellChoice() { return cellChoice; }

    /** Set the position from the camera (hold the robot still). */
    public void snapPosition() { snapRequested = true; }

    // ==================== Info ====================

    public double getTargetRPM() { return targetRPM; }

    /** Smoothed distance to the CELL in inches (camera, else odometry), or null if never seen. */
    public Double getShotDistance() { return shotDistance.get(); }

    public double getRpmOffset() { return rpmOffset; }

    public double getAimOffsetDeg() { return aimOffsetDeg; }

    /** True when the shooter is fast enough to open the stopper. */
    public boolean isAtSpeed() {
        return shooter.isAtSpeed(targetRPM, AutoAimConfig.rpmTolerancePercent);
    }

}
