package org.firstinspires.ftc.teamcode.util;

/**
 * Every device name from the robot configuration, in one place.
 * A name here must match the name in the Driver Station configuration exactly.
 */
public final class HFSConfiguration {

    private HFSConfiguration() {}

    // Drive motors and odometry
    public static final String FRONT_LEFT = "fl";
    public static final String FRONT_RIGHT = "fr";
    public static final String BACK_LEFT = "bl";
    public static final String BACK_RIGHT = "br";
    public static final String PINPOINT = "pinpoint";

    // Shooter
    public static final String SHOOTER_LEFT = "shootLeft";
    public static final String SHOOTER_RIGHT = "shootRight";

    // Intake
    public static final String INTAKE_MOTOR = "intakeMotor";
    public static final String STOPPER = "stopper";
    public static final String FLOWER_LEFT = "flowerLeft";
    public static final String FLOWER_RIGHT = "flowerRight";

    // Sensors and lights
    public static final String LIMELIGHT = "limelight";
    public static final String LED = "ledPod"; // optional
}
