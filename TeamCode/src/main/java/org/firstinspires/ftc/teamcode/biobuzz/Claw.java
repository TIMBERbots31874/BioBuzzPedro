package org.firstinspires.ftc.teamcode.biobuzz;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Claw {

    Servo clawSec1;
    Servo clawSec2;

    double previousPower = -1;

    final double CLAW_SEC1_UP = 0.707;// find pose
    final double CLAW_SEC1_DOWN = 0.292;// find pose
    final double CLAW_SEC2_LEFT = 0.556;
    final double CLAW_SEC2_CENTER = 0.556;
    final double CLAW_SEC2_RIGHT = 0;

    private boolean clawUp = true;
    public enum ClawState{LEFT, CENTER, RIGHT}
    private ClawState state = ClawState.CENTER;

    public boolean getClawUp(){
        return clawUp;
    }

    public void setClawUp(boolean val){
        clawUp = val;
        double pos = clawUp? CLAW_SEC1_UP: CLAW_SEC1_DOWN;
        clawSec1.setPosition(pos);
    }

    public ClawState getState(){
        return state;
    }

    public void setState(ClawState cs){
        state = cs;

        double pos = state == ClawState.LEFT? CLAW_SEC2_LEFT:
                state == ClawState.CENTER? CLAW_SEC2_CENTER:
                        CLAW_SEC2_RIGHT;

        clawSec2.setPosition(pos);

    }



    public void init(HardwareMap hwMap) {
        clawSec1 = hwMap.get(Servo.class, "clawSec1");

        clawSec2 = hwMap.get(Servo.class, "clawSec2");

        setState(ClawState.CENTER);
        setClawUp(true);


    }

}
