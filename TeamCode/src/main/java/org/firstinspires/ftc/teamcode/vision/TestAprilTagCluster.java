package org.firstinspires.ftc.teamcode.vision;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.matrices.OpenGLMatrix;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;

import java.util.List;

@TeleOp
public class TestAprilTagCluster extends LinearOpMode {

    ClusterUtil clusterUtil = new ClusterUtil();

    public void runOpMode(){

        boolean cameraSelected = true;
        boolean useWebCam = true;
        boolean initialized = false;
        List<AprilTagClusterDetection> clusters = null;
        int numDetections = 0;

        while(opModeInInit()){
            boolean aWasPressed = gamepad1.aWasPressed();
            boolean bWasPressed = gamepad1.bWasPressed();

            if (!cameraSelected){
                telemetry.addData("Press A for Webcam, B for Built-in phone camera.","");
            }

            if (!cameraSelected && (aWasPressed || bWasPressed)){
                cameraSelected = true;
                useWebCam = aWasPressed? true : false;
            }

            if (cameraSelected && !initialized){
                telemetry.addData("Initializing","");
                initialized = clusterUtil.init(hardwareMap, useWebCam);
            }

            if (initialized){
                List<AprilTagClusterDetection> newClusters = clusterUtil.getNewClusters();
                if (newClusters != null && !newClusters.isEmpty()){
                    clusters = newClusters;
                    numDetections++;
                }
                if (clusters == null || clusters.isEmpty()){
                    telemetry.addData("No clusters detected yet.","");
                } else {
                    AprilTagClusterDetection c = clusters.get(0);
                    telemetry.addData("Name", c.metadata.name);
                    OpenGLMatrix tagToCamera = ClusterUtil.getRawMatrix(c);
                    float[] d = tagToCamera.getData();
                    telemetry.addData("Cluster-To-Camera",
                            "\n %.1f  %.1f  %.1f  %.1f"
                            + "\n %.1f  %.1f  %.1f  %.1f"
                            + "\n %.1f  %.1f  %.1f  %.1f"
                            + "\n %.1f  %.1f  %.1f  %.1f",
                            d[0], d[4], d[8], d[12],
                            d[1], d[5], d[9], d[13],
                            d[2], d[6], d[10], d[14],
                            d[3], d[7], d[11], d[15]);
                }
            }

            telemetry.update();
        }

    }


}
