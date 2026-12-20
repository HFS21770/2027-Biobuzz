package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.util.AutoAimConfig;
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
        // Y: shoot and aim together, on / off
        if (gamepad1.yWasPressed()) {
            if (robot.commands.shoot.isScheduled()) {
                robot.commands.shoot.cancel();
                robot.commands.aim.cancel();
            } else {
                robot.commands.shoot.schedule();
                robot.commands.aim.schedule();
            }
        }

        // A: collecting on / off
        if (gamepad1.aWasPressed()) {
            if (robot.commands.collect.isScheduled()) robot.commands.collect.cancel();
            else robot.commands.collect.schedule();
        }

        // Left trigger (hold): open the stopper when the shooter is at speed.
        // The second driver's left trigger opens it too (see HFSRobot.secondDriver).
        boolean ready = robot.commands.shoot.isScheduled() && robot.commands.isAtSpeed();
        if (gamepad1.left_trigger > 0.5 && ready) {
            robot.commands.openStopper.schedule();
        } else if (gamepad1.left_trigger <= 0.5 && gamepad2.left_trigger <= 0.5) {
            robot.intake.stopperClose();
        }

        // B (hold): reverse intake
        if (gamepad1.bWasPressed()) robot.commands.reverseIntake.schedule();
        if (gamepad1.bWasReleased()) robot.commands.reverseIntake.cancel();

        // D-pad up / down: shooter RPM. Left / right: aim. Back: reset the aim
        if (gamepad1.dpadUpWasPressed()) robot.commands.changeRPM(AutoAimConfig.rpmStep);
        if (gamepad1.dpadDownWasPressed()) robot.commands.changeRPM(-AutoAimConfig.rpmStep);
        if (gamepad1.dpadLeftWasPressed()) robot.commands.changeAim(AutoAimConfig.aimOffsetStepDeg);
        if (gamepad1.dpadRightWasPressed()) robot.commands.changeAim(-AutoAimConfig.aimOffsetStepDeg);
        if (gamepad1.backWasPressed()) robot.commands.resetAim();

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
