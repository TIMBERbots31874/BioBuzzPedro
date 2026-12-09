package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Const;

@TeleOp
public class TurnTuning extends OpMode {

    Follower follower;
    GoBildaPinpointDriver pinpoint;

    public void init(){
        follower = Constants.create(hardwareMap);
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
    }

    public void start(){
        follower.setPose(new Pose(0,0,0));
        follower.update();
        follower.stop();
    }

    public void loop(){
        follower.update();
        Pose pose = follower.pose();
        telemetry.addData("Pose", "%.1f  %.1f  %.1f", pose.x(), pose.y(),
                Math.toDegrees(pose.heading()));
        telemetry.addData("Encoder Ticks", "X: %d   Y: %d", pinpoint.getEncoderX(),
                pinpoint.getEncoderY());
    }
}
