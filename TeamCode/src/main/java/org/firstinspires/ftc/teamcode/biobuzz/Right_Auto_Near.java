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
public class Right_Auto_Near extends LinearOpMode {

    Follower follower;

    private final PoseFactory p = PoseFactory.degrees();
    private final Pose startPose = p.of(133,36, 180);
    private final Pose shootPose = p.of(130, 36,180);
    private final Pose controlPose1 = p.of(88, 26, 180);
    private final Pose parkPose = p.of(50, 12, 180);

    private final Path path1 = Paths.line(startPose, shootPose).linear(Math.toRadians(180), Math.toRadians(162));
    private final Path parkCurve = Spline.curve(Math.toRadians(-90), Math.toRadians(-180),
           shootPose, controlPose1, parkPose).linear(Math.toRadians(162), Math.toRadians(180));

    Intake intake = new Intake();
    Shooter shooter = new Shooter();

    private Command setIntake(Intake.IntakeState2 state){
        return instant(() -> intake.setState(state));
    }

    private Command setShooter(double speed){
        return instant(() -> shooter.setVelocity(speed));
    }

    private Command reportShooterSpeed(){return instant(() -> {
        telemetry.addData("Shooter Speed", shooter.getVelocity());
        telemetry.update();
    });}

    private Command drivePath(Path path){
        return PedroCommands.follow(follower, path);
    };

    private Command mainCommand(){
        return sequential(
                drivePath(path1),
                setShooter(1220), // 1470
                waitMs(5000),
                reportShooterSpeed(),
                setIntake(Intake.IntakeState2.FORWARD),
                waitMs(5000),
                setShooter(0),
                setIntake(Intake.IntakeState2.STOPPED),
                drivePath(parkCurve)
        );
    }

    @Override
    public void runOpMode() throws InterruptedException {
        Scheduler.reset();

        follower = Constants.create(hardwareMap);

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
