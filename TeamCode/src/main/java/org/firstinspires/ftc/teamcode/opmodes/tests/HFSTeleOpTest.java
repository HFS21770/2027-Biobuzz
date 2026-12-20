package org.firstinspires.ftc.teamcode.opmodes.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.util.AutoAimConfig;
import org.firstinspires.ftc.teamcode.robot.HFSRobot;
import org.firstinspires.ftc.teamcode.util.HiveColor;

/**
 * TeleOp for testing: always starts at (0, 0), and does not read or save the
 * autonomous position. Same buttons as TeleOp Red / Blue.
 * INIT: D-pad left = RED, D-pad right = BLUE.
 */
@TeleOp(name = "TeleOp Test (start 0,0)", group = "Tests")
public class HFSTeleOpTest extends OpMode {

    private HFSRobot robot;
    private HiveColor alliance = HiveColor.RED;

    @Override
    public void init() {
        robot = new HFSRobot(hardwareMap);
    }

    @Override
    public void init_loop() {
        if (gamepad1.dpad_left) alliance = HiveColor.RED;
        if (gamepad1.dpad_right) alliance = HiveColor.BLUE;
        telemetry.addLine("D-pad left = RED, right = BLUE");
        telemetry.addData("Alliance", alliance);
        telemetry.update();
    }

    @Override
    public void start() {
        robot.start(alliance, robot.defaultStartPose());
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

        robot.draw(); // the field in Panels

        // ---------- Telemetry ----------
        Pose pose = robot.localizer.getPose();
        telemetry.addData("Alliance", alliance);
        telemetry.addData("Shooter", robot.commands.shoot.isScheduled() ? "ON" : "off");
        telemetry.addData("RPM", "%.0f / %.0f (%+.0f)", robot.shooter.getVelocityLeft(),
                robot.commands.getTargetRPM(), robot.commands.getRpmOffset());
        telemetry.addData("At speed", robot.commands.isAtSpeed());
        telemetry.addData("Aim", robot.commands.aim.isScheduled() ? robot.autoAim.getSource() : "off");
        telemetry.addData("Aim offset deg", robot.commands.getAimOffsetDeg());
        telemetry.addData("Collecting", robot.commands.collect.isScheduled());
        telemetry.addData("x / y", "%.1f / %.1f", pose.x(), pose.y());
        telemetry.addData("Heading deg", Math.toDegrees(pose.heading()));
        telemetry.update();
    }

    @Override
    public void stop() {
        if (robot != null) robot.stop();
    }
}
