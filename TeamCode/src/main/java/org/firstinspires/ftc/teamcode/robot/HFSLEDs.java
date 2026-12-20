package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.util.HFSConfiguration;

/**
 * The robot's LED (goBILDA RGB light on a servo port).
 * If it is not in the robot configuration, nothing happens.
 */
public class HFSLEDs {

    public enum Color {
        OFF(0.0),
        RED(0.277),
        GREEN(0.500);

        private final double position;

        Color(double position) {
            this.position = position;
        }
    }

    private final Servo led; // null if it is not configured

    public HFSLEDs(HardwareMap hardwareMap) {
        led = hardwareMap.tryGet(Servo.class, HFSConfiguration.LED);
    }

    public void setColor(Color color) {
        if (led != null) led.setPosition(color.position);
    }
}
