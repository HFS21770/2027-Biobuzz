package org.firstinspires.ftc.teamcode.robot;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.util.HFSConfiguration;

/**
 * The robot's LED (goBILDA RGB light on a servo port).
 * If it is not in the robot configuration, nothing happens.
 */
@Configurable
public class HFSLEDs {

    public enum Color { OFF, RED, GREEN }

    // Servo positions of the colors (can be changed live in Panels).
    // From goBILDA: below 1100 microseconds the light is OFF, and red is exactly 1100 (0.277).
    // 0.277 comes out as 1099, so stay a bit above it. Too high turns orange (0.333).
    public static double redPosition = 0.285;
    public static double greenPosition = 0.500;

    private final Servo led; // null if it is not configured

    public HFSLEDs(HardwareMap hardwareMap) {
        led = hardwareMap.tryGet(Servo.class, HFSConfiguration.LED);
    }

    public void setColor(Color color) {
        if (led == null) return;
        switch (color) {
            case RED: led.setPosition(redPosition); break;
            case GREEN: led.setPosition(greenPosition); break;
            default: led.setPosition(0); break;
        }
    }
}
