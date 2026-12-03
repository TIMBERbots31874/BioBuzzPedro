package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

@TeleOp
public class TestServo extends LinearOpMode {

    Servo servo;
    double pos = 0.5;

    @Override
    public void runOpMode() throws InterruptedException {

        servo = hardwareMap.get(Servo.class,"clawSec1");

        while(opModeInInit()){
            if (gamepad1.aWasPressed()){
                servo = hardwareMap.get(Servo.class, "clawSec1");
            }

            if (gamepad1.bWasPressed()){
                servo = hardwareMap.get(Servo.class, "clawSec2");
            }
        }

        servo.setPosition(pos);

        while (opModeIsActive()){
            if (gamepad1.dpad_up){
                pos = Range.clip(pos + 0.002,0,1);
            } else if (gamepad1.dpad_down) {
                pos = Range.clip(pos - 0.002,0,1);
            }

            servo.setPosition(pos);
            telemetry.addData("pos", pos);
            telemetry.update();

        }

    }

}
