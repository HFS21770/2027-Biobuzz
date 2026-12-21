package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.HFSRobot;
import org.firstinspires.ftc.teamcode.util.HiveColor;
import org.firstinspires.ftc.teamcode.util.PoseStorage;

/** BLUE TeleOp. The robot's parts are in robot/HFSRobot. */
@TeleOp(name = "00 TeleOp Blue", group = "TeleOps")
public class HFSTeleOpBlue extends OpMode {

    private HFSRobot robot;
    private Pose startPose;

    @Override
    public void init() {
        robot = new HFSRobot(hardwareMap);
        startPose = robot.savedStartPose();
    }

    @Override
    public void init_loop() {
        // Check this before PLAY: did the autonomous save its end position?
        telemetry.addData("Start position from", robot.startPoseSource);
        telemetry.addData("x / y (field)", "%.1f / %.1f", PoseStorage.fieldPose == null ? 0 : PoseStorage.fieldPose.x(),
                PoseStorage.fieldPose == null ? 0 : PoseStorage.fieldPose.y());
        telemetry.addData("Heading deg", Math.toDegrees(startPose.heading()));
        telemetry.update();
    }

    @Override
    public void start() {
        robot.start(HiveColor.BLUE, startPose);
        robot.commands.rumbleAtSpeed(gamepad1).schedule();
    }

    @Override
    public void loop() {
        robot.firstDriver(gamepad1); // all the buttons: see HFSRobot
        robot.drive(gamepad1);
        robot.update();
        robot.secondDriver(gamepad2); // backup, after the commands
        robot.savePosition();
        robot.draw(); // the field in Panels
    }

    @Override
    public void stop() {
        if (robot != null) robot.stop();
    }
}
