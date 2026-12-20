package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.pedropathing.ivy.pedro.PedroCommands.hold;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Config.CameraCalibrationStore;
import org.firstinspires.ftc.teamcode.RobotSystems.AprilTagSystem;
import org.firstinspires.ftc.teamcode.RobotSystems.AprilTagSystem.CellChoice;
import org.firstinspires.ftc.teamcode.RobotSystems.AprilTagSystem.HiveTarget;
import org.firstinspires.ftc.teamcode.RobotSystems.AutoAim;
import org.firstinspires.ftc.teamcode.RobotSystems.Comands;
import org.firstinspires.ftc.teamcode.RobotSystems.HiveField;
import org.firstinspires.ftc.teamcode.RobotSystems.HiveLocalizer;
import org.firstinspires.ftc.teamcode.RobotSystems.Intake;
import org.firstinspires.ftc.teamcode.RobotSystems.Shooter;
import org.firstinspires.ftc.teamcode.Util.FieldDrawer;
import org.firstinspires.ftc.teamcode.Util.HiveColor;
import org.firstinspires.ftc.teamcode.Util.PoseStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * BLUE autonomous from the FAR side, written with Ivy commands.
 * Drive up, wait until the CELL in front of the robot is up (the HIVE tipped),
 * shoot, park. Same route as AutoBlueFar.
 */
@Configurable
@Autonomous(name = "Auto BLUE far side (Ivy)", group = "Autonomous", preselectTeleOp = "00 TeleOp Blue")
public class AutoBlueFarIvy extends LinearOpMode {

    // ===== Settings (can also be changed in Panels) =====
    public static double feedMs = 4000;       // how long balls are fed into the shooter
    public static double pathMaxMs = 7000;    // give up on a path after this
    public static double arriveToleranceIn = 3; // how close counts as arrived
    public static double hiveUpMinIn = 41;    // tag height above this = the CELL is up
    public static double hiveStableMs = 500;  // it must stay up this long before shooting
    public static double parkAtMs = 28000;    // time since START: stop waiting / shooting and go park
    public static double shootDistanceIn = 42.6; // shot distance if the camera sees nothing (inches)

    // ===== Points: the RED points, mirrored =====
    private final PoseFactory pose = PoseFactory.degrees().mirrorX(70.75);

    private final Pose start = pose.of(60, 133, 90);
    private final Pose shot = pose.of(60, 128, 90);
    private final Pose parkStart = pose.of(60, 128, 0);
    private final Pose park = pose.of(11.7444, 121.6636, 0);

    // ===== Paths =====
    private final Path path1 = Paths.line(start, shot).linear(start, shot);
    private final Path path2 = Paths.line(parkStart, park).constant(park);

    private Follower follower;
    private Intake intake;
    private Shooter shooter;
    private AprilTagSystem camera;
    private HiveLocalizer localizer;
    private final AutoAim autoAim = new AutoAim();
    private Comands commands;
    private FieldDrawer drawer;

    private final ElapsedTime autoTimer = new ElapsedTime(); // time since START
    private final ElapsedTime upTimer = new ElapsedTime();   // how long the CELL has been up
    private boolean tipped = false; // stays true once seen, even if the camera loses the tags

    @Override
    public void runOpMode() {
        // ===== Setup (INIT) =====
        follower = Constants.create(hardwareMap);
        intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap);
        CameraCalibrationStore.load();
        camera = new AprilTagSystem(hardwareMap);
        localizer = new HiveLocalizer(follower);
        HiveField.setPedroIsField(true); // the paths are in field coordinates
        drawer = new FieldDrawer();

        commands = new Comands(shooter, autoAim, intake, follower, localizer, camera);
        commands.start(HiveColor.BLUE, start); // sets the start position
        commands.setCell(CellChoice.FAR);      // shoot by the far CELL
        commands.defaultDistanceIn = shootDistanceIn;
        follower.update();
        intake.stopperClose();

        // Until START: show the paths on the field
        while (!isStarted() && !isStopRequested()) {
            drawer.drawPaths(start, path1, path2);
            telemetry.addLine("Auto BLUE far side (Ivy) ready");
            telemetry.update();
            sleep(100);
        }
        if (isStopRequested()) return;
        autoTimer.reset();

        // ===== The autonomous =====
        Scheduler.schedule(watchHive());
        Scheduler.schedule(routine());

        while (opModeIsActive()) {
            commands.update(); // runs the commands and moves the robot
            PoseStorage.fieldPose = localizer.getPose(); // for the TeleOp

            telemetry.addData("Tipped", tipped);
            telemetry.addData("Time", autoTimer.seconds());
            telemetry.addData("RPM", "%.0f / %.0f", shooter.getVelocityLeft(), commands.getTargetRPM());
            telemetry.addData("x / y", "%.1f / %.1f", follower.pose().x(), follower.pose().y());
            telemetry.update();
            drawer.drawPaths(follower.pose(), path1, path2);
        }

        // ===== End: turn everything off =====
        Scheduler.reset();
        intake.stopIntake();
        shooter.stopShooter();
        follower.stop();
        camera.stop();
        PoseStorage.save(); // for the TeleOp, also after an app restart
    }

    /** The whole autonomous, step by step. */
    private Command routine() {
        // Wait for the HIVE, then shoot: at speed -> open the stopper -> feed
        Command shootWhenReady = sequential(
                waitUntil(() -> tipped),
                deadline(
                        sequential(
                                waitUntil(() -> commands.isAtSpeed() && atSpot(shot)),
                                commands.openStopper,
                                waitMs(feedMs)),
                        commands.shoot)); // runs until the line above is done

        return sequential(
                drive(path1),                                          // to the shoot spot
                race(deadline(shootWhenReady, hold(follower, shot)),  // hold the spot and shoot, but...
                        waitUntil(() -> autoTimer.milliseconds() > parkAtMs)), // ...not after parkAtMs
                drive(path2));                                         // park
    }

    /** At the point and facing the right way (within 3 degrees)? */
    private boolean atSpot(Pose spot) {
        double error = spot.heading() - follower.pose().heading();
        error = Math.toDegrees(Math.atan2(Math.sin(error), Math.cos(error)));
        double distance = Math.hypot(spot.x() - follower.pose().x(), spot.y() - follower.pose().y());
        return distance < arriveToleranceIn && Math.abs(error) < 3;
    }

    /** Drive a path; give up after pathMaxMs. */
    private Command drive(Path path) {
        return race(follow(follower, path), waitMs(pathMaxMs));
    }

    /** Runs all the time: is the far CELL up (the HIVE tipped)? */
    private Command watchHive() {
        return infinite(() -> {
            HiveTarget target = camera.getCluster(HiveColor.BLUE, false); // far CELL only
            // No tags or a low CELL restarts the "up" timer
            if (target == null || target.upIn < hiveUpMinIn) upTimer.reset();
            if (upTimer.milliseconds() > hiveStableMs) tipped = true;
        });
    }
}
