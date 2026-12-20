package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.HFSRobot;
import org.firstinspires.ftc.teamcode.util.HiveColor;

/** BLUE TeleOp. The robot's parts are in robot/HFSRobot. */
@TeleOp(name = "00 TeleOp Blue", group = "TeleOps")
public class HFSTeleOpBlue extends OpMode {

    private HFSRobot robot;

    @Override
    public void init() {
        robot = new HFSRobot(hardwareMap);
    }

    @Override
    public void start() {
        robot.start(HiveColor.BLUE, robot.savedStartPose());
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
