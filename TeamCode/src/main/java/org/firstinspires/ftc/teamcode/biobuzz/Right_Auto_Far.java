package org.firstinspires.ftc.teamcode.biobuzz;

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

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.pathutil.Spline;


@Autonomous
public class Right_Auto_Far extends LinearOpMode {

    Follower follower;

    private final PoseFactory p = PoseFactory.degrees();
    private final Pose startPose = p.of(133,59, 180);
    private final Pose shootPose = p.of(131.9, 59,180);
    private final Pose controlPose1 = p.of(95, 61,180);
    private final Pose controlPose2 = p.of(47, 61, 180);
    private final Pose controlPose3 = p.of(24, 59, 180);

    private final Pose parkPose = p.of(23, 14, 180);

    private final Path path1 = Paths.line(startPose, shootPose).linear(Math.toRadians(180), Math.toRadians(-175));//-175
    private final Path parkCurve1 = Spline.curve(Math.toRadians(180),Math.toRadians(180),controlPose1, controlPose2,
            controlPose3).constant(Math.toRadians(180));
    private final Path parkLine2 = Paths.line(controlPose3, parkPose).constant(Math.toRadians(180));

    Intake intake = new Intake();
    Shooter shooter = new Shooter();

    private Command setIntake(Intake.IntakeState2 state){
        return instant(() -> intake.setState(state));
    }

    private Command setShooter(double speed){
        return instant(() -> shooter.setVelocity(speed));
    }

    private Command drivePath(Path path){
        return PedroCommands.follow(follower, path);
    };

    private Command mainCommand(){
        return sequential(
                drivePath(path1),
                setShooter(1220), //1200
                waitMs(4500),
                setIntake(Intake.IntakeState2.FORWARD),
                waitMs(5000),
                setShooter(0),
                setIntake(Intake.IntakeState2.STOPPED),
                drivePath(parkCurve1),
                drivePath(parkLine2)
        );
    }

    @Override
    public void runOpMode() throws InterruptedException {
        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        shooter.init(hardwareMap);
        intake.init(hardwareMap);

        Scheduler.schedule(mainCommand());

        waitForStart();

        follower.setPose(startPose);
        follower.update();

        while (opModeIsActive()){
            follower.update();
            Scheduler.execute();
        }

    }
}
