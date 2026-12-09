package org.firstinspires.ftc.teamcode.biobuzz;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Intake {

    //in = intake motor
    private DcMotorEx intake1;
    private DcMotorEx intake2;
    private DcMotorEx intake3;
    private boolean stage3On = false;

    private boolean all = false;

    public enum IntakeState{
        FORWARD, REVERSE, STOPPED
    }

    public enum IntakeState2{
            FORWARD, REVERSE, STOPPED
    }

//    private double intakeS;

    private IntakeState currentState = IntakeState.STOPPED;
    private IntakeState2 currentState2 = IntakeState2.STOPPED;

    public void init(HardwareMap hwMap) {
        intake1 = hwMap.get(DcMotorEx.class, "IN1");
        intake1.setDirection(DcMotorEx.Direction.REVERSE);
        intake1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        intake2 = hwMap.get(DcMotorEx.class, "IN2");
        intake2.setDirection(DcMotorEx.Direction.FORWARD);
        intake2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        intake3 = hwMap.get(DcMotorEx.class, "IN3");
        intake3.setDirection(DcMotorEx.Direction.REVERSE);
        intake3.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        setState(IntakeState.STOPPED);
    }



    public void setState(IntakeState newState) {
        currentState = newState;

        switch (currentState) {
            case FORWARD:
                intake2.setPower(-1.0);
                intake3.setPower(-0.3);
                intake1.setPower(1.0);
                break;
            case REVERSE:
                intake2.setPower(0.0);
                intake3.setPower(0.0);
                intake1.setPower(-1.0);
                break;
            case STOPPED:
                intake2.setPower(0.0);
                intake3.setPower(0.0);
                intake1.setPower(0.0);

        }
    }

    public void setState(IntakeState2 newState2){
        currentState2 = newState2;

        switch (currentState2){
            case FORWARD:
                intake1.setPower(1.0);
                intake2.setPower(1.0);
                intake3.setPower(0.3);
                break;
            case REVERSE:
                intake1.setPower(-1.0);
                intake2.setPower(-1.0);
                intake3.setPower(-0.3);
                break;
            case STOPPED:
                intake1.setPower(0.0);
                intake2.setPower(0.0);
                intake3.setPower(0.0);
        }
    }

    public IntakeState getCurrentState() {
        return currentState;
    }

    public IntakeState2 getCurrentState2(){
        return currentState2;
    }
    public boolean isStage3On(){
        return stage3On;
    }

    public void setStage3(boolean value){
        stage3On = value;
        if (stage3On){
            intake3.setPower(0.3);
            intake2.setPower(1);
        } else {
            intake3.setPower(0.0);
            intake2.setPower(0.0);
        }
    }

    public boolean run(){return all;}

    public void setrun(boolean value){
        all = value;
        if (all){
            intake1.setPower(1.0);
            intake2.setPower(1.0);
            intake3.setPower(0.3);
        } else {
            intake1.setPower(0.0);
            intake2.setPower(0.0);
            intake3.setPower(0.0);
        }
    }


//        if (intakeS = 1.0){
//            intake.setDirection(DcMotorEx.Direction.FORWARD);
//        }else (intakeS = 0.0){
//            intake.setPower(DcMotor.ZeroPowerBehavior.BRAKE);
//        }



}
