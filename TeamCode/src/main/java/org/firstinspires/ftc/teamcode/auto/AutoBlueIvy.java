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
 * BLUE autonomous, one shot, written with Ivy commands:
 * shoot, collect at the wall, park. Same route as AutoRed.
 */
@Configurable
@Autonomous(name = "Auto BLUE (Ivy)", group = "Autonomous", preselectTeleOp = "00 TeleOp Blue")
public class AutoBlueIvy extends LinearOpMode {

    // ===== Settings (can also be changed in Panels) =====
    public static double feedMs = 4000;       // how long balls are fed into the shooter
    public static double pathMaxMs = 7000;    // give up on a path after this
    public static double arriveToleranceIn = 3; // how close counts as arrived
    public static double waitAtWallMs = 1000; // wait at the collect point
    public static double shootDistanceIn = 44.7; // shot distance if the camera sees nothing (inches)

    // ===== Points: (x, y, heading in degrees) =====
    private final PoseFactory pose = PoseFactory.degrees().mirrorX(70.75); // the RED points, mirrored: x -> 141.5 - x, heading -> 180 - heading

    private final Pose start = pose.of(56, 9, 270);
    private final Pose shot1 = pose.of(56, 14, 270);

    private final Pose wallStart = pose.of(56, 14, 180);
    private final Pose wallControl = pose.of(40, 7, 0);
    private final Pose wall = pose.of(9, 7, 180);

    private final Pose park = pose.of(12, 90, 270);
    private final Pose parkControl1 = pose.of(37.7926, 15.1091, 0);
    private final Pose parkControl2 = pose.of(19.1451, 54.3956, 0);
    private final Pose face180 = pose.of(0, 0, 180); // only the heading is used
    private final Pose face270 = pose.of(0, 0, 270); // only the heading is used

    // ===== Paths =====
    private final Path path1 = Paths.line(start, shot1).linear(start, shot1);

    private final Path path2 = Paths.curve(wallStart, wallControl, wall).constant(wall);

    // Park: 180 at first, turns to 270 between 20% and 50% of the way
    private final Path path3 = Paths.curve(wall, parkControl1, parkControl2, park).heading(
            Interpolator.piecewise()
                    .until(0.2, Interpolator.linear(face180, face180))
                    .until(0.5, Interpolator.linear(face180, face270))
                    .until(1, Interpolator.linear(face270, face270)));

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
            drawer.drawPaths(start, path1, path2, path3);
            telemetry.addLine("Auto BLUE (Ivy) ready");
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
            drawer.drawPaths(follower.pose(), path1, path2, path3);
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
                drive(path1),                  // to the shoot spot
                shoot(shot1, feedMs),                 // shoot the preload
                deadline(                      // collecting runs until the park path ends
                        sequential(
                                drive(path2),              // to the wall
                                waitMs(waitAtWallMs),
                                drive(path3)),             // park
                        commands.collect));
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
