package org.firstinspires.ftc.teamcode.robot;

import org.firstinspires.ftc.teamcode.util.HFSConfiguration;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Intake {
    DcMotor intakeMotor;

    Servo stopper;

    Servo flowerRight;
    Servo flowerLeft;

    public final HFSLEDs leds; // red = stopper closed, green = open

    public Intake(HardwareMap hardwareMap){
        intakeMotor = hardwareMap.dcMotor.get(HFSConfiguration.INTAKE_MOTOR);
        stopper = hardwareMap.servo.get(HFSConfiguration.STOPPER);
        leds = new HFSLEDs(hardwareMap);
        flowerRight = hardwareMap.servo.get(HFSConfiguration.FLOWER_RIGHT);
        flowerLeft = hardwareMap.servo.get(HFSConfiguration.FLOWER_LEFT);
        flowerLeft.setDirection(Servo.Direction.REVERSE);
        flowerRight.setPosition(0);
        flowerLeft.setPosition(0);
        stopperClose();
    }
    public void startIntake(){
      intakeMotor.setPower(0.6);
    }

    public void stopIntake(){
        intakeMotor.setPower(0);
    }
    public void reversIntake(){
        intakeMotor.setPower(-1);
    }

    /** Lets the balls through to the shooter. */
    public void stopperOpen(){
        stopper.setPosition(0.167);
        leds.setColor(HFSLEDs.Color.GREEN);
    }

    /** Blocks the balls (also the position at init). */
    public void stopperClose(){
        stopper.setPosition(0);
        leds.setColor(HFSLEDs.Color.RED);
    }
}
