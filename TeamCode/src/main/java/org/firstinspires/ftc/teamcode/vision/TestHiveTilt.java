package org.firstinspires.ftc.teamcode.vision;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.matrices.OpenGLMatrix;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;

import java.util.List;

@TeleOp
public class TestHiveTilt extends LinearOpMode {

    ClusterUtil clusterUtil = new ClusterUtil();

    public void runOpMode(){

        boolean cameraSelected = true;
        boolean useWebCam = true;
        boolean initialized = false;
        List<AprilTagClusterDetection> clusters = null;
        int numDetections = 0;

        while(opModeInInit()){
            if (!initialized){
                initialized = clusterUtil.init(hardwareMap, true);
            }

            if (!initialized){
                continue;
            }


            boolean hiveTilted = clusterUtil.isHiveTilted(new Pose(9, 59, 0) );
            telemetry.addData("Hive tilted", hiveTilted);
            telemetry.update();
        }

    }


}
