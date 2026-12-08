package org.firstinspires.ftc.teamcode.biobuzz;

import static org.firstinspires.ftc.teamcode.biobuzz.Intake.IntakeState.REVERSE;
import static org.firstinspires.ftc.teamcode.biobuzz.Intake.IntakeState.STOPPED;

import com.pedropathing.api.Paths;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.InstantiableUserConfigurationType;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.Random;
import java.util.RandomAccess;

/**
 *   BIOBUZZ COMPETITIONS TELEOP
 *
 *   GAMEPAD1:
 *   Left stick: Driving        Right Stick:
 *   Left Trigger: Turning      Right Trigger: Turning
 *   Left Bumper: Intake RVS    Right Bumper: Intake FWD
 *   A: Speed Mode      B:        X: FieldCentric Toggle      Y: HoldPose Toggle
 *   Dpad_Up:     DPad_Down: Resset Pose
 *   Dpad_Left: Set Autodrive Target Pose   Dpad_Right: Autodrive (Press and hold)
 *
 *   Back Buttun: Intake3rd stage
 *
 *   GAMEPAD2:
 *   Left Stick:                Right Stick:
 *   Left Trigger:              Right Trigger:
 *   Left Bumper: shooter big balls   Right Bumper: Shooter small balls
 *   A:   swipe claw               B:  claw up                   X:  center claw        Y:  run all intakes
 *   Dpad_Up: full intake in               DPad_Down: full intake out
 *   Dpad_Left:                     DPad_Right:
 *
 */

@TeleOp
public class BB_TeleOp extends OpMode {


    private Follower follower;
    enum SpeedMode{SLOW, MED, FAST}
    private SpeedMode speedMode =  SpeedMode.SLOW;
    private boolean fieldCentric = false;
    private boolean holdpose = false;
    private GoBildaPinpointDriver pinpoint;
    private Intake intake = new Intake();

    private Shooter shooter = new Shooter();
    private double highShooterSpeed = 1360;//this is where to change the speed, 1395
    private double lowShooterSpeed = 1210;//1140

   private double shooterSpeed = highShooterSpeed;

   private Claw claw = new Claw();

    private Pose targetPose = null;
    private Path pathToTarget = null;


    Intake.IntakeState intakeState = STOPPED;

    public void init(){
       follower = Constants.create(hardwareMap);

       if(follower == null){
           telemetry.addData("nullfollower","");
       }

        intake.init(hardwareMap);

        shooter.init(hardwareMap);

        claw.init(hardwareMap);

    }

    public void start(){
        follower.setPose(new Pose(0,0,0));
    }





    public void loop(){

        // HANDLE DRIVE TRAIN

        if(gamepad1.aWasPressed()){
            if(speedMode == SpeedMode.SLOW) speedMode = SpeedMode.MED;
            else if (speedMode == SpeedMode.MED) speedMode = SpeedMode.FAST;
            else speedMode = SpeedMode.SLOW;
        }

        if (gamepad1.xWasPressed()){
            fieldCentric = !fieldCentric;
        }

        if (gamepad1.yWasPressed()){
            holdpose = !holdpose;
        }

        if(gamepad1.dpadDownWasPressed()){
            Pose newPose = new Pose(follower.pose().x(),follower.pose().y(),0);
            follower.setPose(newPose);
        }

        telemetry.addData("Speed Mode", speedMode);
        telemetry.addData("fieldCentric", fieldCentric);
        telemetry.addData("holdpose", holdpose);

        double scale = speedMode == SpeedMode.SLOW? 2.0
                : speedMode == SpeedMode.MED? 1.5 : 1.0;

        double px = -gamepad1.left_stick_y;
        double py = -gamepad1.left_stick_x ;
        double pa = gamepad1.left_trigger-gamepad1.right_trigger;

        DrivePowers drivePowers;


        if(gamepad1.dpadLeftWasPressed()){
            targetPose = follower.pose();
        }

        if (gamepad1.dpadRightWasPressed()){
            Pose actualTarget = targetPose;
            if (actualTarget != null) {
                pathToTarget = Paths.line(follower.pose(), actualTarget)
                        .linear(follower.pose().heading(),actualTarget.heading());
                follower.follow(pathToTarget);
            }
        }

        if(pathToTarget !=null && (!gamepad1.dpad_right || !follower.isBusy())){
            pathToTarget = null;
        }

        if(pathToTarget == null ) {

            if (fieldCentric) {
                drivePowers = ManualDrive.fieldCentric(px, py, pa, follower.pose().heading());
            } else {
                drivePowers = new DrivePowers(px, py, pa);
            }

            if (holdpose) {
                ManualDrive.driveOrHold(follower, drivePowers);
            } else {
                follower.manual(drivePowers);
            }
        }

        follower.update();

        Pose pose = follower.pose();
        telemetry.addData("pose","x: %.1f  y: %.1f  h: %.1f",
                pose.x(),pose.y(),Math.toDegrees(pose.heading()));


        // HANDLE INTAKE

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

        if (gamepad1.backWasPressed()){
            intake.setStage3(!intake.isStage3On());
        }

        if (gamepad2.yWasPressed()){
            intake.setrun(!intake.run());
        }

        boolean dpadUpWasPressed = gamepad2.dpadUpWasPressed();
        boolean dpadDownWasPressed = gamepad2.dpadDownWasPressed();

        switch (intake.getCurrentState2()){
            case FORWARD:
                if (dpadDownWasPressed) intake.setState(Intake.IntakeState2.REVERSE);
                else if (dpadUpWasPressed) intake.setState(Intake.IntakeState2.STOPPED);
                break;
            case STOPPED:
                if (dpadDownWasPressed) intake.setState(Intake.IntakeState2.REVERSE);
                else if (dpadUpWasPressed) intake.setState(Intake.IntakeState2.FORWARD);
                break;
            case REVERSE:
                if (dpadDownWasPressed) intake.setState(Intake.IntakeState2.STOPPED);
                else if (dpadUpWasPressed) intake.setState(Intake.IntakeState2.FORWARD);
        }


        // HANDLE SHOOTER

//        boolean leftBumperWasPressed = gamepad2.leftBumperWasPressed();
//        boolean rightBumperWasPressed = gamepad2.rightBumperWasPressed();

//        switch (shooter.getCurrentState()){
//            case RUNBIG:
//                if (rightBumperWasPressed) shooter.setSpeedMode(Shooter.ShooterState.RUNBIG);
//                else if (leftBumperWasPressed)shooter.setSpeedMode(Shooter.ShooterState.STOPPED);
//
//
//        }

        if (gamepad2.leftBumperWasPressed()){
          shooterSpeed = highShooterSpeed + lowShooterSpeed - shooterSpeed;

          if (shooter.getPower() > 0.0001){
              shooter.setVelocity(shooterSpeed);
          }


       }

//        if (gamepad1.dpadUpWasPressed()){
//            shooterSpeed = highShooterSpeed;
//        }
//        if (gamepad1.dpadDownWasPressed()){
//            shooterSpeed = lowShooterSpeed;
//        }

        if (gamepad2.rightBumperWasPressed()){

            if (shooter.getPower() < 0.0001){
                shooter.setVelocity(shooterSpeed);
            }else{
                shooter.setVelocity(0);
            }
        }

        telemetry.addData("shooter speed" , shooterSpeed);

        // HANDLE CLAW

        if (gamepad2.xWasPressed()){
            claw.setState(Claw.ClawState.CENTER);
        }

        if (gamepad2.aWasPressed()){
            if (claw.getState() == Claw.ClawState.RIGHT){
                claw.setState(Claw.ClawState.LEFT);
            } else {
                claw.setState(Claw.ClawState.RIGHT);
            }
        }

        if (gamepad2.bWasPressed()){
            if (claw.getClawUp()){
                claw.setClawUp(false);
            } else {
                claw.setClawUp(true);
            }
        }
        telemetry.addData("Claw", "%s  up? %b", claw.getState(), claw.getClawUp());
        telemetry.update();


    }



}
