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
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "AutoPath", group = "Autonomous")
public class tip3 extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 8, 180);
    private final Pose path1 = poseFactory.of(9, 8, 180);
    private final Pose point2Start = poseFactory.of(9, 8, 180);
    private final Pose point2 = poseFactory.of(46.4315, 126.3338, 90);
    private final Pose point2Control1 = poseFactory.of(53.7658, 5.6968, 0);
    private final Pose point2Control2 = poseFactory.of(16.9174, 119.1524, 0);
    private final Pose point3 = poseFactory.of(46.3127, 132.3975, 90);
    private final Pose point4 = poseFactory.of(46.7307, 126.5101, 90);
    private final Pose point5 = poseFactory.of(9, 103.1188, -90);
    private final Pose point5Control1 = poseFactory.of(6.7869, 129.0472, 0);
    private final Pose point5Segment1Start = poseFactory.of(9, 103.1188, 90);
    private final Pose point5Segment1End = poseFactory.of(9, 103.1188, -90);
    private final Pose point5Segment2Heading = poseFactory.of(9, 103.1188, -90);
    private final Pose point6 = poseFactory.of(51.6218, 25.4492, -180);
    private final Pose point6Control1 = poseFactory.of(50, 150, 0);
    private final Pose point6Control2 = poseFactory.of(8.6946, 31.4892, 0);
    private final Pose point6Segment1Heading = poseFactory.of(51.6218, 25.4492, -90);
    private final Pose point6Segment2Start = poseFactory.of(51.6218, 25.4492, -90);
    private final Pose point6Segment2End = poseFactory.of(51.6218, 25.4492, 180);
    private final Pose point7 = poseFactory.of(9, 47.2751, 180);
    private final Pose point7Control1 = poseFactory.of(23.9562, 28.0946, 0);
    private final Pose point7Control2 = poseFactory.of(31.3323, 46.0392, 0);
    private final Pose point8 = poseFactory.of(51.786, 25.1646, 152.6715);
    private final Pose point8Segment1Heading = poseFactory.of(51.786, 25.1646, 180);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                follow(follower, path2()),
                follow(follower, path3()),
                follow(follower, path4()),
                follow(follower, path5()),
                follow(follower, path6()),
                follow(follower, path7()),
                follow(follower, path8())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.curve(point2Start, point2Control1, point2Control2, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.line(point2, point3).constant(point3);
    }

    public Path path4() {
        return Paths.line(point3, point4).constant(point4);
    }

    public Path path5() {
        return Paths.curve(point4, point5Control1, point5).heading(Interpolator.piecewise().until(0.7, Interpolator.linear(point5Segment1Start, point5Segment1End)).until(1, Interpolator.constant(point5Segment2Heading)));
    }

    public Path path6() {
        return Paths.curve(point5, point6Control1, point6Control2, point6).heading(Interpolator.piecewise().until(0.5, Interpolator.constant(point6Segment1Heading)).until(1, Interpolator.linear(point6Segment2Start, point6Segment2End)));
    }

    public Path path7() {
        return Paths.curve(point6, point7Control1, point7Control2, point7).constant(point7);
    }

    public Path path8() {
        return Paths.line(point7, point8).heading(Interpolator.piecewise().until(0.3, Interpolator.constant(point8Segment1Heading)).until(1, Interpolator.tangent.reverse()));
    }
}
