package org.firstinspires.ftc.teamcode.autons;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.flowermech;
import org.firstinspires.ftc.teamcode.subsystems.flywheel;
import org.firstinspires.ftc.teamcode.subsystems.gate;
import org.firstinspires.ftc.teamcode.subsystems.intake;
import org.firstinspires.ftc.teamcode.subsystems.turret;

import java.util.List;

@Autonomous(name = "AutoPath", group = "Autonomous")
public class tip3 extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(31, 8, 180);
    private final Pose path1 = poseFactory.of(11, 8, 180);
    private final Pose point2 = poseFactory.of(31, 8, 180);
    private final Pose point3 = poseFactory.of(10.1971, 95.2199, 90);
    private final Pose point3Control1 = poseFactory.of(11.1596, 57.4785, 0);
    private final Pose point3Segment1Heading = poseFactory.of(10.1971, 95.2199, 180);
    private final Pose point3Segment2Start = poseFactory.of(10.1971, 95.2199, 180);
    private final Pose point3Segment2End = poseFactory.of(10.1971, 95.2199, 69);
    private final Pose point3Segment3Heading = poseFactory.of(10.1971, 95.2199, 90);
    turret tur;
    flywheel shooter;
    gate gate;
    flowermech flowermech;

    intake intake;

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                waitMs(5000),
                instant(() -> gate.open()),
                instant(() -> intake.loop(true,false)),
                waitMs(3000),
                instant(() -> gate.close()),
                follow(follower, path1()),
                waitMs(5000),


                follow(follower, path2()),
                instant(() -> gate.open()),
                waitMs(1000),
                instant(() -> intake.loop(true,false)),
                waitMs(3000),

                follow(follower, path3())
        );

    }


    List<LynxModule> allHubs;


    @Override
    public void runOpMode() {
        ServoImplEx tur1 = (ServoImplEx) hardwareMap.get(Servo.class, "tur1");
        ServoImplEx tur2 = (ServoImplEx) hardwareMap.get(Servo.class, "tur2");
        tur = new turret(tur1, tur2);
        tur.init();

        LynxModule controlHub = hardwareMap.get(LynxModule.class, "Control Hub");
        DcMotorEx fly = hardwareMap.get(DcMotorEx.class, "fly");
        // Replace these gains with the tuned values from FlywheelPIDFTuner:
        // (motor, voltageSensor, kp, ki, kd, kv, ks)
        shooter = new flywheel(fly, controlHub);
        shooter.init();

        Servo gat = hardwareMap.get(Servo.class, "gate");
        gate = new gate(gat);
        gate.init();

        Servo chFM = hardwareMap.get(Servo.class, "chFM");
        Servo ehFM = hardwareMap.get(Servo.class, "ehFM");
        flowermech = new flowermech(chFM,ehFM);
        flowermech.init();

        DcMotorEx intk = hardwareMap.get(DcMotorEx.class, "in");
        intake = new intake(intk);
        intake.init();
        intake.setSpeeds(.8,1);



        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule module : allHubs) {
            module.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());
        ElapsedTime loopTimer = new ElapsedTime();

        while (opModeIsActive()) {
            for (LynxModule hub : allHubs) {
                hub.clearBulkCache();
            }

            follower.update();
            Scheduler.execute();
            double pedroX = follower.pose().x();
            double pedroY = follower.pose().y();
            double pedroH = Math.toDegrees(follower.pose().heading());

            double x = pedroY - 72;
            double y = 72 - pedroX;
            double h = AngleUnit.normalizeDegrees(pedroH - 90);

            telemetry.addData("x", x);
            telemetry.addData("y", y);
            telemetry.addData("heading", h);

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            Pose2D robotPose = new Pose2D(DistanceUnit.INCH, x, y, AngleUnit.DEGREES, h);
            Pose2D goalPose = robotPose.getX(DistanceUnit.INCH) < 0
                    ? new Pose2D(DistanceUnit.INCH, -12, 11, AngleUnit.RADIANS, 0)
                    : new Pose2D(DistanceUnit.INCH, 12, 11, AngleUnit.RADIANS, 0);




            shooter.loopTargetRPM(3100);
//            tur.setAngle(-115);
            tur.loop(robotPose,goalPose,0);
            telemetry.addData("Raw RPM", shooter.getRawRPM());
            telemetry.addData("Filtered RPM", shooter.getCurrentRPM());
            telemetry.addData("Flywheel power", shooter.getPowerOutput());
            double loopMs = loopTimer.milliseconds();
            loopTimer.reset();
            telemetry.addData("Loop ms", loopMs);
            telemetry.addData("Loop Hz", loopMs > 0 ? 1000.0 / loopMs : 0);
            telemetry.update();
        }
    }

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.line(path1, point2).reverseTangent();
    }

    public Path path3() {
        return Paths.curve(point2, point3Control1, point3).heading(Interpolator.piecewise().until(0.2, Interpolator.constant(point3Segment1Heading)).until(0.6, Interpolator.linear(point3Segment2Start, point3Segment2End)).until(1, Interpolator.constant(point3Segment3Heading)));
    }
}