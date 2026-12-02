package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.biobuzz.Intake;
import org.firstinspires.ftc.teamcode.biobuzz.Shooter;

@TeleOp
public class TestShooter extends LinearOpMode {

    private Shooter sh = new Shooter();
    private Intake in = new Intake();
    private double velocity = 900;

    public void runOpMode() {
        sh.init(hardwareMap);
        in.init(hardwareMap);

        waitForStart();
        in.setState(Intake.IntakeState.FORWARD);

        sh.setVelocity(velocity);

        while (opModeIsActive()){
            if(gamepad1.dpadUpWasPressed()){
                velocity += 10;
                sh.setVelocity(velocity);
            }
            if(gamepad1.dpadDownWasPressed()){
                velocity -= 10;
                sh.setVelocity(velocity);
            }
            telemetry.addData("set speed",velocity);
            telemetry.addData("Actual Speed", sh.shm.getVelocity());
            telemetry.update();
        }

    }
}
