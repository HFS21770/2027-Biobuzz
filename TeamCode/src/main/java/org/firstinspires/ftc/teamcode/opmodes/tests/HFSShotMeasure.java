package org.firstinspires.ftc.teamcode.opmodes.tests;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.robot.HFSRobot;
import org.firstinspires.ftc.teamcode.util.HiveColor;

import java.io.File;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Collects shot measurements (distance + RPM + result) to improve Shooter.MEASUREMENTS.
 *
 * Starts at (0, 0) like the other tests. The buttons are the TeleOp's (HFSRobot):
 *   Y = shoot + aim, A = intake, L2 (hold) = open the stopper, D-pad up / down = RPM +/-,
 *   R1 (hold) = slow driving. The second driver is the backup, as in the TeleOp.
 *
 * How to measure: stand at a distance, shoot, and change the RPM with the D-pad until the
 * shot goes in. Then mark it:
 *   L3 = switch the RPM between MANUAL (the number below) and BY DISTANCE (the curve)
 *   X  = the shot went IN
 *   L1 = SHORT (fell before the HIVE: more RPM is needed)
 *   R2 = LONG (flew over it: less RPM is needed)
 *   Options = delete the last mark
 *   R3 (right stick click, HOLD 2 seconds) = delete ALL the marks (and the file)
 *
 * In MANUAL (the default) the RPM is startRPM, which you can also change live in Panels,
 * plus the D-pad steps. Nothing depends on the distance, like the old Shot Tuning.
 *
 * Every mark is saved to FIRST/shot_measurements.csv (kept between runs). The telemetry shows
 * the IN shots as lines to paste into MEASUREMENTS in Shooter.java.
 * INIT: D-pad left = RED, D-pad right = BLUE.
 */
@Configurable
@TeleOp(name = "Shot Measure", group = "Tests")
public class HFSShotMeasure extends OpMode {

    // RPM in MANUAL mode (also changeable in Panels)
    public static double startRPM = 1300;

    private static final File FILE = new File(AppUtil.FIRST_FOLDER, "shot_measurements.csv");

    private static class Mark {
        final double distanceIn, rpm;
        final String result; // IN / SHORT / LONG

        Mark(double distanceIn, double rpm, String result) {
            this.distanceIn = distanceIn;
            this.rpm = rpm;
            this.result = result;
        }
    }

    private HFSRobot robot;
    private TelemetryManager panels;
    private HiveColor alliance = HiveColor.RED;
    private final List<Mark> marks = new ArrayList<>();
    private boolean rightTriggerWasDown = false;
    private boolean manualRpm = true;
    private long clearHoldStartNanos = 0; // when R3 started being held, 0 = not held
    private String message = "";

    @Override
    public void init() {
        robot = new HFSRobot(hardwareMap);
        panels = PanelsTelemetry.INSTANCE.getTelemetry();
        load();
    }

    @Override
    public void init_loop() {
        if (gamepad1.dpad_left) alliance = HiveColor.RED;
        if (gamepad1.dpad_right) alliance = HiveColor.BLUE;
        telemetry.addLine("D-pad left = RED, right = BLUE");
        telemetry.addData("Alliance", alliance);
        telemetry.addData("Marks from earlier runs", marks.size());
        telemetry.update();
    }

    @Override
    public void start() {
        robot.start(alliance, robot.defaultStartPose());
        robot.commands.rumbleAtSpeed(gamepad1).schedule();
    }

    @Override
    public void loop() {
        // ---------- RPM: manual or by distance ----------
        if (gamepad1.leftStickButtonWasPressed()) manualRpm = !manualRpm;
        robot.commands.fixedRPM = manualRpm ? startRPM : null;

        // ---------- Marks ----------
        if (gamepad1.xWasPressed()) mark("IN");
        if (gamepad1.leftBumperWasPressed()) mark("SHORT");
        boolean rightTrigger = gamepad1.right_trigger > 0.5;
        if (rightTrigger && !rightTriggerWasDown) mark("LONG");
        rightTriggerWasDown = rightTrigger;
        // R3 held for 2 seconds: delete everything
        if (gamepad1.right_stick_button) {
            if (clearHoldStartNanos == 0) clearHoldStartNanos = System.nanoTime();
            if (System.nanoTime() - clearHoldStartNanos > 2_000_000_000L) {
                int count = marks.size();
                marks.clear();
                save();
                message = "deleted all " + count + " marks";
                clearHoldStartNanos = System.nanoTime() + 1_000_000_000_000L; // not again until released
                gamepad1.rumble(500);
            }
        } else {
            clearHoldStartNanos = 0;
        }
        if (gamepad1.optionsWasPressed() && !marks.isEmpty()) {
            Mark last = marks.remove(marks.size() - 1);
            save();
            message = String.format(Locale.US, "deleted %.1f in, %.0f RPM, %s", last.distanceIn, last.rpm, last.result);
        }

        // ---------- Robot (same as the TeleOp) ----------
        robot.firstDriver(gamepad1);
        robot.drive(gamepad1);
        robot.update();
        robot.secondDriver(gamepad2);
        robot.draw();

        // ---------- Telemetry: Panels (the dashboard) and the Driver Station ----------
        Double distance = robot.commands.getShotDistance();
        panels.addData("Distance in", distance == null ? "not seen yet" : String.format(Locale.US, "%.1f", distance));
        panels.addData("RPM mode", manualRpm ? "MANUAL (startRPM + D-pad)" : "BY DISTANCE (the curve + D-pad)");
        panels.addData("Target RPM (with D-pad)", String.format(Locale.US, "%.0f (%+.0f)",
                robot.commands.getTargetRPM(), robot.commands.getRpmOffset()));
        panels.addData("Left RPM", robot.shooter.getVelocityLeft());
        panels.addData("Right RPM", robot.shooter.getVelocityRight());
        panels.addData("At speed", robot.commands.isAtSpeed());
        panels.addLine("X = IN, L1 = SHORT, R2 = LONG, Options = delete last, hold R3 = delete all");
        panels.addData("Message", message);
        panels.addData("Marks", counts());
        int from = Math.max(0, marks.size() - 5);
        for (int i = from; i < marks.size(); i++) {
            Mark m = marks.get(i);
            panels.addData("#" + (i + 1), String.format(Locale.US, "%.1f in, %.0f RPM, %s", m.distanceIn, m.rpm, m.result));
        }
        panels.addLine("--- paste into MEASUREMENTS (shots that went IN) ---");
        panels.addLine(pasteBlock());
        panels.update(telemetry);
    }

    @Override
    public void stop() {
        if (robot != null) robot.stop();
    }

    // ===== Marks =====

    private void mark(String result) {
        Double distance = robot.commands.getShotDistance();
        if (distance == null) {
            message = "no distance yet: let the camera see the HIVE first";
            return;
        }
        double rpm = robot.commands.getTargetRPM();
        marks.add(new Mark(distance, rpm, result));
        save();
        message = String.format(Locale.US, "saved %.1f in, %.0f RPM, %s", distance, rpm, result);
    }

    private String counts() {
        int in = 0, tooShort = 0, tooLong = 0;
        for (Mark m : marks) {
            if (m.result.equals("IN")) in++;
            else if (m.result.equals("SHORT")) tooShort++;
            else tooLong++;
        }
        return "IN " + in + ", SHORT " + tooShort + ", LONG " + tooLong;
    }

    /** The IN shots as Java lines: {distance, rpm}, */
    private String pasteBlock() {
        StringBuilder sb = new StringBuilder();
        for (Mark m : marks) {
            if (m.result.equals("IN")) {
                sb.append(String.format(Locale.US, "{%.1f, %.0f}, ", m.distanceIn, m.rpm));
            }
        }
        return sb.length() == 0 ? "(no IN shots yet)" : sb.toString();
    }

    // ===== File: distance,rpm,result =====

    private void save() {
        StringBuilder sb = new StringBuilder("distanceIn,rpm,result\n");
        for (Mark m : marks) {
            sb.append(String.format(Locale.US, "%.2f,%.0f,%s\n", m.distanceIn, m.rpm, m.result));
        }
        ReadWriteFile.writeFile(FILE, sb.toString());
    }

    private void load() {
        if (!FILE.exists()) return;
        try {
            for (String line : ReadWriteFile.readFile(FILE).split("\n")) {
                String[] v = line.trim().split(",");
                if (v.length != 3 || v[0].equals("distanceIn")) continue;
                marks.add(new Mark(Double.parseDouble(v[0]), Double.parseDouble(v[1]), v[2]));
            }
        } catch (RuntimeException e) {
            marks.clear(); // broken file: start over
        }
    }
}
