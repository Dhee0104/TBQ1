package org.firstinspires.ftc.teamcode.teleops;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.flywheel;
import org.firstinspires.ftc.teamcode.subsystems.gate;
import org.firstinspires.ftc.teamcode.subsystems.intake;
import org.firstinspires.ftc.teamcode.subsystems.turret;

import java.util.List;

/*
 * Shot data collection.
 * D-pad up/down: RPM +/- 50. D-pad left/right: turret trim left/right 1 deg.
 * LT: intake. RT: shoot (gate opens only when RPM is ready and turret can reach).
 */
@Config
@TeleOp(name = "dataPoint", group = "Competition")
public class dataPoint extends OpMode {

    // Adjustable from the D-pad or FTC Dashboard
    public static double targetFlywheelRpm = 3000.0;
    public static double rpmTolerance = 100.0;

    private turret tur;
    private drivetrain dt;
    private gate gate;
    private flywheel shooter;
    private intake intake;

    private List<LynxModule> allHubs;

    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime telemetryTimer = new ElapsedTime();

    private double goalX = -5;
    private double angleOffset = 0;

    // RPM at the moment the trigger was first pulled
    private double shotStartRpm = 0;
    private double shotStartDistance = 0;
    private boolean wasShooting = false;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        ServoImplEx tur1 = (ServoImplEx) hardwareMap.get(Servo.class, "tur1");
        ServoImplEx tur2 = (ServoImplEx) hardwareMap.get(Servo.class, "tur2");
        tur = new turret(tur1, tur2);
        tur.init();

        LynxModule controlHub = hardwareMap.get(LynxModule.class, "Control Hub");
        shooter = new flywheel(hardwareMap.get(DcMotorEx.class, "fly"), controlHub);
        shooter.init();

        gate = new gate(hardwareMap.get(Servo.class, "gate"));
        gate.init();

        intake = new intake(hardwareMap.get(DcMotorEx.class, "in"));
        intake.init();

        dt = new drivetrain(hardwareMap);
        dt.init(new Pose2D(DistanceUnit.INCH, -48, 0, AngleUnit.RADIANS, Math.PI / 2));

        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule module : allHubs) {
            module.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        telemetry.addData("Status", "dataPoint Initialized & Ready");
        telemetry.update();
    }

    @Override
    public void loop() {
        double loopTimeMs = loopTimer.milliseconds();
        loopTimer.reset();

        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }

        // Tuning inputs
        if (gamepad1.dpadUpWasPressed()) targetFlywheelRpm += 50;
        if (gamepad1.dpadDownWasPressed()) targetFlywheelRpm = Math.max(0, targetFlywheelRpm - 50);
        if (gamepad1.dpadLeftWasPressed()) angleOffset += 1;
        if (gamepad1.dpadRightWasPressed()) angleOffset -= 1;

        dt.loop(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x, false);
        Pose2D robotPose = dt.getPose();

        // Buffer so the goal doesn't flip back and forth at x = 0
        double x = robotPose.getX(DistanceUnit.INCH);
        if (x > 6) goalX = 5;
        else if (x < -6) goalX = -5;
        Pose2D goalPose = new Pose2D(DistanceUnit.INCH, goalX, -5, AngleUnit.RADIANS, 0);

        double distance = Math.hypot(
                goalX - x,
                goalPose.getY(DistanceUnit.INCH) - robotPose.getY(DistanceUnit.INCH));

        // Aim and spin up before deciding whether to open the gate
        tur.loop(robotPose, goalPose, angleOffset);
        shooter.loopTargetRPM(targetFlywheelRpm);

        boolean shooting = gamepad1.right_trigger > .5;
        boolean ready = tur.isTargetReachable() && shooter.isAtTargetRPM(rpmTolerance);

        if (shooting && !wasShooting) {
            shotStartRpm = shooter.getCurrentRPM();
            shotStartDistance = distance;
        }
        wasShooting = shooting;

        intake.loop(gamepad1.left_trigger > .5 || shooting, false);
        gate.loop(shooting && ready);

        // Numbers without format strings can be graphed in FTC Dashboard
        if (telemetryTimer.milliseconds() > 100) {
            telemetry.addData("Ready To Shoot", ready);
            telemetry.addData("Distance to Goal", distance);
            telemetry.addData("Target RPM", targetFlywheelRpm);
            telemetry.addData("Filtered RPM", shooter.getCurrentRPM());
            telemetry.addData("Raw RPM", shooter.getRawRPM());
            telemetry.addData("Power Output", shooter.getPowerOutput());
            telemetry.addData("Last Shot Distance", shotStartDistance);
            telemetry.addData("Last Shot RPM", shotStartRpm);
            telemetry.addData("Turret Trim", angleOffset);
            telemetry.addData("Turret Angle", tur.getCurrentTargetAngle());
            telemetry.addData("Robot X", x);
            telemetry.addData("Robot Y", robotPose.getY(DistanceUnit.INCH));
            telemetry.addData("Robot Heading", robotPose.getHeading(AngleUnit.DEGREES));
            telemetry.addData("Loop ms", loopTimeMs);
            telemetry.update();
            telemetryTimer.reset();
        }
    }

    @Override
    public void stop() {
        tur.end();
        shooter.end();
        intake.loop(false, false);
        dt.end();
    }
}