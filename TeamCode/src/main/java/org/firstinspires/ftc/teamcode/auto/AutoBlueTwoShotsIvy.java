package org.firstinspires.ftc.teamcode.auto;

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
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Config.CameraCalibrationStore;
import org.firstinspires.ftc.teamcode.RobotSystems.AprilTagSystem;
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
 * BLUE autonomous, two shots, written with Ivy commands:
 * shoot, collect at the wall, shoot on the far side, park. Same route as AutoRedTwoShots.
 */
@Configurable
@Autonomous(name = "Auto BLUE 2 shots (Ivy)", group = "Autonomous", preselectTeleOp = "00 TeleOp Blue")
public class AutoBlueTwoShotsIvy extends LinearOpMode {

    // ===== Settings (can also be changed in Panels) =====
    public static double firstShotMs = 4000;   // how long balls are fed (first shot)
    public static double secondShotMs = 6000;  // how long balls are fed (second shot)
    public static double pathMaxMs = 10000;    // give up on a path after this
    public static double arriveToleranceIn = 3; // how close counts as arrived
    public static double waitAtWallMs = 2000;  // wait at the collect point
    public static double shootDistanceIn = 44.7; // shot distance if the camera sees nothing (inches)

    // ===== Points: (x, y, heading in degrees) =====
    private final PoseFactory pose = PoseFactory.degrees().mirrorX(70.75); // the RED points, mirrored: x -> 141.5 - x, heading -> 180 - heading

    private final Pose start = pose.of(56, 9, 270);
    private final Pose shot1 = pose.of(56, 14, 270);

    private final Pose wallStart = pose.of(56, 14, 180);
    private final Pose wallControl = pose.of(40, 7, 0);
    private final Pose wall = pose.of(9, 7, 180);

    private final Pose cross1 = pose.of(37.7926, 15.1091, 0);
    private final Pose cross2 = pose.of(19.1451, 54.3956, 0);
    private final Pose cross3 = pose.of(22.7787, 96.8362, 0);
    private final Pose shot2 = pose.of(55.9193, 122, 90);
    private final Pose face180 = pose.of(0, 0, 180); // only the heading is used
    private final Pose face90 = pose.of(0, 0, 90);   // only the heading is used

    private final Pose park = pose.of(11.7444, 121.6636, 90);

    // ===== Paths =====
    private final Path path1 = Paths.line(start, shot1).linear(start, shot1);

    private final Path path2 = Paths.curve(wallStart, wallControl, wall).constant(wall);

    // Far side: 180 at first, turns to 90 between 20% and 50% of the way
    private final Path path3 = Paths.curve(wall, cross1, cross2, cross3, shot2).heading(
            Interpolator.piecewise()
                    .until(0.2, Interpolator.linear(face180, face180))
                    .until(0.5, Interpolator.linear(face180, face90))
                    .until(1, Interpolator.linear(face90, face90)));

    private final Path path4 = Paths.line(shot2, park).linear(shot2, park);

    private Follower follower;
    private Intake intake;
    private Shooter shooter;
    private AprilTagSystem camera;
    private HiveLocalizer localizer;
    private final AutoAim autoAim = new AutoAim();
    private Comands commands;
    private FieldDrawer drawer;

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
        commands.defaultDistanceIn = shootDistanceIn;
        follower.update();
        intake.stopperClose();

        // Until START: show the paths on the field
        while (!isStarted() && !isStopRequested()) {
            drawer.drawPaths(start, path1, path2, path3, path4);
            telemetry.addLine("Auto BLUE 2 shots (Ivy) ready");
            telemetry.update();
            sleep(100);
        }
        if (isStopRequested()) return;

        // ===== The autonomous =====
        Scheduler.schedule(routine());

        while (opModeIsActive()) {
            commands.update(); // runs the commands and moves the robot
            PoseStorage.fieldPose = localizer.getPose(); // for the TeleOp

            telemetry.addData("RPM", "%.0f / %.0f", shooter.getVelocityLeft(), commands.getTargetRPM());
            telemetry.addData("x / y", "%.1f / %.1f", follower.pose().x(), follower.pose().y());
            telemetry.update();
            drawer.drawPaths(follower.pose(), path1, path2, path3, path4);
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
        return sequential(
                collectWhile(drive(path1)),    // to the first shoot spot
                shoot(shot1, firstShotMs),
                collectWhile(sequential(       // collect at the wall, then to the second spot
                        drive(path2),
                        waitMs(waitAtWallMs),
                        drive(path3))),
                shoot(shot2, secondShotMs),
                collectWhile(drive(path4)));   // park
    }

    /** Runs the given command with the intake collecting. */
    private Command collectWhile(Command command) {
        return deadline(command, commands.collect);
    }

    /** Hold the spot; when at speed and in place, open the stopper and feed for ms. */
    private Command shoot(Pose spot, double ms) {
        return deadline(
                sequential(
                        waitMs(300),
                        waitUntil(() -> commands.isAtSpeed() && atSpot(spot)),
                        commands.openStopper,
                        waitMs(ms)),
                commands.shoot,          // these two run until the lines above are done
                hold(follower, spot));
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
}
