package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.biobuzz.Intake;

@TeleOp
public class RunIntake extends LinearOpMode {

    private Intake  intake = new Intake();

    public void runOpMode(){
        intake.init(hardwareMap);

        waitForStart();

        while (opModeIsActive()){
            boolean lbWasPressed = gamepad1.leftBumperWasPressed();
            boolean rbWasPressed = gamepad1.rightBumperWasPressed();

            switch (intake.getCurrentState()){
                case FORWARD:
                    if (lbWasPressed) intake.setState(Intake.IntakeState.REVERSE);
                    else if (rbWasPressed) intake.setState(Intake.IntakeState.STOPPED);
                    break;
                case STOPPED:
                    if (lbWasPressed) intake.setState(Intake.IntakeState.REVERSE);
                    else if (rbWasPressed) intake.setState(Intake.IntakeState.FORWARD);
                    break;
                case REVERSE:
                    if (lbWasPressed) intake.setState(Intake.IntakeState.STOPPED);
                    else if (rbWasPressed) intake.setState(Intake.IntakeState.FORWARD);
            }
        }
    }
}