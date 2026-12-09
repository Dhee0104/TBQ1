package org.firstinspires.ftc.teamcode.teleops;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.subsystems.flowermech;
import org.firstinspires.ftc.teamcode.subsystems.turret;
import org.firstinspires.ftc.teamcode.subsystems.flywheel;
import org.firstinspires.ftc.teamcode.subsystems.intake;
import org.firstinspires.ftc.teamcode.subsystems.gate;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain;

import java.util.List;
@Config
@TeleOp(name = "dataPoint", group = "Competition")
public class dataPoint extends OpMode {

    private turret tur;
    private drivetrain dt;
    private gate gate;
    private flywheel shooter;
    private intake intake;
    private flowermech flowermech;

    List<LynxModule> allHubs;

    private ElapsedTime loopTimer = new ElapsedTime();
    private ElapsedTime telemetryTimer = new ElapsedTime();

    // Adjustable Flywheel Target RPM via D-pad
    public static double targetFlywheelRpm = 3000.0;

    // Debounce timers for D-pad button presses
    private boolean lastDpadUp = false;
    private boolean lastDpadDown = false;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        ServoImplEx tur1 = (ServoImplEx) hardwareMap.get(Servo.class, "tur1");
        ServoImplEx tur2 = (ServoImplEx) hardwareMap.get(Servo.class, "tur2");
        tur = new turret(tur1, tur2);
        tur.init();

        LynxModule controlHub = hardwareMap.get(LynxModule.class, "Control Hub");

        DcMotorEx fly = hardwareMap.get(DcMotorEx.class, "fly");
        shooter = new flywheel(fly, controlHub);
        shooter.init();

        Servo gat = hardwareMap.get(Servo.class, "gate");
        gate = new gate(gat);

        DcMotorEx intk = hardwareMap.get(DcMotorEx.class, "in");
        intake = new intake(intk);

        dt = new drivetrain(hardwareMap);
        dt.init(new Pose2D(DistanceUnit.INCH, -48, 6.7, AngleUnit.RADIANS, Math.PI / 2));

        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule module : allHubs) {
            module.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        telemetry.addData("Status", "TeleOp Initialized & Ready");
        telemetry.update();
    }

    @Override
    public void init_loop() {}

    @Override
    public void start() {}

    @Override
    public void loop() {
        double loopTimeMs = loopTimer.milliseconds();
        loopTimer.reset();
        double loopHz = (loopTimeMs > 0) ? (1000.0 / loopTimeMs) : 0;

        // Clear bulk cache ONCE at the start of the loop
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }

        // ==========================================
        // 1. D-PAD RPM TUNING
        // ==========================================
        if (gamepad1.dpad_up && !lastDpadUp) {
            targetFlywheelRpm += 50; // Increase RPM by 100
        }
        if (gamepad1.dpad_down && !lastDpadDown) {
            targetFlywheelRpm = Math.max(0.0, targetFlywheelRpm - 50); // Decrease RPM by 100
        }
        lastDpadUp = gamepad1.dpad_up;
        lastDpadDown = gamepad1.dpad_down;

        // ==========================================
        // 2. DRIVETRAIN CONTROLS (GamePad 1)
        // ==========================================
        double drive = -gamepad1.left_stick_y;
        double strafe = gamepad1.left_stick_x;
        double turn = gamepad1.right_stick_x;

        dt.loop(drive, strafe, turn, false);

        Pose2D robotPose = dt.getPose();
        Pose2D goalPose = robotPose.getX(DistanceUnit.INCH) < 0
                ? new Pose2D(DistanceUnit.INCH, -5, -5, AngleUnit.RADIANS, 0)
                : new Pose2D(DistanceUnit.INCH, 5, -5, AngleUnit.RADIANS, 0);

        double distance = Math.hypot(
                goalPose.getX(DistanceUnit.INCH) - robotPose.getX(DistanceUnit.INCH),
                goalPose.getY(DistanceUnit.INCH) - robotPose.getY(DistanceUnit.INCH)
        );

        // ==========================================
        // 3. SUBSYSTEM CONTROLS & AUTOMATION
        // ==========================================
        // Flywheel always runs at the target RPM set by D-pad
        shooter.loopTargetRPM(targetFlywheelRpm);

        // Intake triggered by Right Trigger (or Bumpers if preferred)
        boolean isIntaking = gamepad1.right_trigger > 0.5;
        intake.loop(isIntaking, false);

        // Gate Automation: Closed when intaking, Open when intake stops
        boolean gateClosed = isIntaking;
        gate.loop(gateClosed);

        // Turret tracking
        double turretPos = tur.loop(robotPose, goalPose);

        // ==========================================
        // 4. TELEMETRY DASHBOARD (10Hz / 100ms)
        // ==========================================
        if (telemetryTimer.milliseconds() > 100) {
            telemetry.addLine("=== MATCH TELEMETRY ===");
            telemetry.addData("Robot X (in)", "%.1f", robotPose.getX(DistanceUnit.INCH));
            telemetry.addData("Robot Y (in)", "%.1f", robotPose.getY(DistanceUnit.INCH));
            telemetry.addData("Distance to Goal (in)", "%.1f", distance);

            // Raw numbers (no format strings) appear as plottable checkboxes in FTC Dashboard
            telemetry.addData("Target Flywheel RPM", targetFlywheelRpm);
            telemetry.addData("Current Flywheel RPM", shooter.getCurrentRPM());
            telemetry.addData("Current Flywheel RPM", shooter.getRawRPM());
            telemetry.addData("Current power output", shooter.getPowerOutput());

            telemetry.addData("Turret Current Angle", "%.1f deg", tur.getCurrentTargetAngle());
            telemetry.addData("Intake Active", isIntaking);
            telemetry.addData("Gate State", gateClosed ? "CLOSED" : "OPEN");
            telemetry.addData("Loop Time", "%.2f ms (%.0f Hz)", loopTimeMs, loopHz);

            telemetry.update();
            telemetryTimer.reset();
        }
    }

    @Override
    public void stop() {
        tur.end();
        shooter.end();
        intake.loop(false, false);
    }
}