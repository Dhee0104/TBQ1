package org.firstinspires.ftc.teamcode.teleops;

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
import org.firstinspires.ftc.teamcode.subsystems.drivetrain; // Uncomment when ready

import java.util.List;

@TeleOp(name = "Main Competition TeleOp", group = "Competition")
public class teleop extends OpMode {

    private turret tur;
    private drivetrain dt;
    private gate gate;
    private flywheel shooter;
    private intake intake;
    private flowermech flowermech;

    List<LynxModule> allHubs;

    double shooterOffset=0;
    double angleOffset=0;
    double goalX = -5;

    // Aim points. TOP and BOTTOM are placeholders: set them from the real goal size
    static final double GOAL_Y_TOP = -12;
    static final double GOAL_Y_MIDDLE = -10;
    static final double GOAL_Y_BOTTOM = -8;

    // Gate only opens when the flywheel is within this many RPM of target
    static final double RPM_TOLERANCE = 100;

    double goalY = GOAL_Y_MIDDLE;
    private ElapsedTime loopTimer = new ElapsedTime();
    private ElapsedTime telemetryTimer = new ElapsedTime();

    /*
    RT -> shoot hold (gate open before intake on)
    LT -> intake hold (gate closed)
    LB -> flowermach toggle

    gamepad 2:
    reloc top and bottom with dpad up down
     trigger offsets rpm by 50 an

     */

    @Override
    public void init() {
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

        dt = new drivetrain(hardwareMap);
        dt.init(new Pose2D(DistanceUnit.INCH, -48, 0, AngleUnit.RADIANS, Math.PI / 2));

        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule module : allHubs) {
            module.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        telemetry.addData("Status", "TeleOp Initialized & Ready");
        telemetry.update();
    }


    @Override
    public void init_loop() {
        // Optional: Run tasks while waiting for the match to start
    }

    @Override
    public void start() {
        // Executed once when the driver hits PLAY
    }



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
        // 1. DRIVETRAIN CONTROLS (GamePad 1)
        // ==========================================
        // Fetch robot pose ONCE per loop cycle to prevent redundant USB/I2C queries
        double drive = -gamepad1.left_stick_y;
        double strafe = gamepad1.left_stick_x;
        double turn = gamepad1.right_stick_x;

        dt.loop(drive, strafe, turn, false);

        Pose2D robotPose = dt.getPose();
        double x = robotPose.getX(DistanceUnit.INCH);
        if (x > 6) goalX = 12;
        else if (x < -6) goalX = -12;

        // Aim point depends on which tiles we're on (3 in. buffer at each boundary)
        double y = robotPose.getY(DistanceUnit.INCH);
        if (y > 27) goalY = GOAL_Y_BOTTOM;
        else if (y < -27) goalY = GOAL_Y_TOP;
        else if (Math.abs(y) < 21) goalY = GOAL_Y_MIDDLE;
        Pose2D goalPose = new Pose2D(DistanceUnit.INCH, goalX, goalY, AngleUnit.RADIANS, 0);



        double distance = Math.hypot(
                goalPose.getX(DistanceUnit.INCH) - robotPose.getX(DistanceUnit.INCH),
                goalPose.getY(DistanceUnit.INCH) - robotPose.getY(DistanceUnit.INCH)
        );

        if(gamepad2.aWasPressed()){
            shooterOffset -=50;
        }
        if(gamepad2.yWasPressed()){
            shooterOffset +=50;
        }
        if(gamepad2.bWasPressed()){
            shooterOffset =0;
        }

        if(gamepad2.leftBumperWasPressed() || gamepad1.dpadLeftWasPressed()){
            angleOffset +=2;
        }
        if(gamepad2.rightBumperWasPressed() || gamepad1.dpadRightWasPressed()){
            angleOffset -=2;
        }

        if( gamepad1.dpadUpWasPressed()){
            dt.setPose(new Pose2D(DistanceUnit.INCH,-65,65,AngleUnit.RADIANS,0));
        }
        if(gamepad1.dpadDownWasPressed()){
            dt.setPose(new Pose2D(DistanceUnit.INCH,-65,-65,AngleUnit.RADIANS,0));
        }




        shooter.loop(distance,shooterOffset );
        double current = intake.loop(!(gamepad2.left_stick_button),gamepad2.left_stick_button);
        flowermech.loop(gamepad1.left_bumper);

        // Aim first, so the gate uses this loop's result
        double pos = tur.loop(robotPose, goalPose,angleOffset);
        boolean ready = tur.isTargetReachable() && shooter.isAtTargetRPM(RPM_TOLERANCE);
        gate.loop(gamepad1.right_trigger > .5 && ready);



        // ==========================================
        // 2. TELEMETRY DASHBOARD (Throttled to 10Hz / every 100ms)
        // ==========================================
        // Throttling telemetry prevents Wi-Fi packet congestion and drastically speeds up loop times
        if (telemetryTimer.milliseconds() > 100) {
            telemetry.addLine("=== MATCH TELEMETRY ===");
            telemetry.addData("Robot X (in)", "%.1f", robotPose.getX(DistanceUnit.INCH));
            telemetry.addData("Robot Y (in)", "%.1f", robotPose.getY(DistanceUnit.INCH));
            telemetry.addData("Robot Heading (deg)", "%.1f", Math.toDegrees(robotPose.getHeading(AngleUnit.RADIANS)));
            telemetry.addData("Goal X (in)", "%.1f", goalPose.getX(DistanceUnit.INCH));
            telemetry.addData("Goal Y (in)", "%.1f", goalPose.getY(DistanceUnit.INCH));
            telemetry.addData("Distance to Goal (in)", "%.1f", distance);
            telemetry.addData("Ready To Shoot", ready);
            telemetry.addData("Target RPM", "%.0f", shooter.getTargetRPM());
            telemetry.addData("Current RPM", "%.0f", shooter.getCurrentRPM());
            telemetry.addData("Turret Current Angle", "%.1f deg", tur.getCurrentTargetAngle());
            telemetry.addData("Turret Current pos:", pos);
            telemetry.addData(" Current intake:", current);
            telemetry.addData("LT", "%.2f", gamepad1.left_trigger);
            telemetry.addData("RT", "%.2f", gamepad1.right_trigger);
            telemetry.addData("LT or RT:", (gamepad1.left_trigger>.1) || (gamepad1.right_trigger>.1));
            telemetry.addData("Turn", "%.2f", turn);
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
        dt.end();
    }
}