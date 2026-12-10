package org.firstinspires.ftc.teamcode.biobuzz;

import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.pedro.PedroCommands;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.vision.ClusterUtil;


@Autonomous
public class Left_Auto_Camera extends LinearOpMode {

    Follower follower;

    private final PoseFactory p = PoseFactory.degrees();
    private final Pose startPose = p.of(9,59, 0);
    private final Pose shootPose = p.of(21, 59,0);
//    private final Pose controlPose1 = p.of(23, 26, 0);
    private final Pose parkPose = p.of(23, 12, 0);

    private final Path path1 = Paths.line(startPose, shootPose).linear(Math.toRadians(0), Math.toRadians(15));
//    private final Path parkCurve = Spline.curve(Math.toRadians(-90), Math.toRadians(-180),
//           shootPose, controlPose1, parkPose).linear(Math.toRadians(165), Math.toRadians(180));
    private final Path parkLine = Paths.line(shootPose, parkPose).linear(Math.toRadians(15),0);

    Intake intake = new Intake();
    Shooter shooter = new Shooter();

    private ClusterUtil clusterUtil = new ClusterUtil();

    ElapsedTime et = new ElapsedTime();
    boolean hiveTilted = false;


    private Command setIntake(Intake.IntakeState2 state){
        return instant(() -> intake.setState(state));
    }

    private Command setShooter(double speed){
        return instant(() -> shooter.setVelocity(speed));
    }

    private Command drivePath(Path path){
        return PedroCommands.follow(follower, path);
    };

    private Command waitForTilt(){
        return Command.build()
                .setStart(()-> et.reset())
                .setDone(()-> {
                    if (!hiveTilted){
                        hiveTilted = clusterUtil.isHiveTilted(follower.pose());
                        if (hiveTilted) et.reset();
                    }
                    if ((hiveTilted && et.seconds() > 3)  || (!hiveTilted && et.seconds() > 20)) return true;
                    return false;
                });

    }

    private Command mainCommand() {
        return sequential(
                setShooter(1220),
                waitForTilt(),
                conditional(() -> hiveTilted,
                        sequential(
                                drivePath(path1),
                                setIntake(Intake.IntakeState2.FORWARD),
                                waitMs(5000),
                                setShooter(0),
                                setIntake(Intake.IntakeState2.STOPPED),
                                drivePath(parkLine)
                        ),
                        drivePath(parkLine)
                )
        );
    }

    @Override
    public void runOpMode() throws InterruptedException {
        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        shooter.init(hardwareMap);
        intake.init(hardwareMap);
        clusterUtil.init(hardwareMap,true);


        waitForStart();

        Scheduler.schedule(mainCommand());

        et.reset();

        follower.setPose(startPose);
        follower.update();

        while (opModeIsActive()){
            follower.update();
            Scheduler.execute();
        }

    }
}
