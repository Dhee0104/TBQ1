//package org.firstinspires.ftc.teamcode.tests;
//
//import com.qualcomm.robotcore.eventloop.opmode.OpMode;
//import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
//import com.qualcomm.robotcore.hardware.DcMotorEx;
//
//import org.firstinspires.ftc.teamcode.subsystems.flywheel;
//import org.firstinspires.ftc.teamcode.subsystems.intake;
//
//@TeleOp(name = "Shooter RPM Test", group = "Calibration")
//public class dataCollector extends OpMode {
//
//    private flywheel shooter;
//    private intake intake;
//
//    private boolean mechanismsActive = false;
//    private double targetRpm = 3000.0; // Default starting RPM target
//
//    // Debounce variables to prevent triggers from changing RPM too fast per press
//
//
//    @Override
//    public void init() {
//        DcMotorEx fly = hardwareMap.get(DcMotorEx.class,"fly");
//        DcMotorEx in = hardwareMap.get(DcMotorEx.class,"in");
//        shooter = new flywheel(fly,,.0005,0,0,.00022);
//        intake = new intake(in);
//
//        telemetry.addData("Status", "Ready. Press A to start, B to stop. Use Triggers to adjust RPM by 50.");
//        telemetry.update();
//    }
//
//    @Override
//    public void loop() {
//        // 1. Button Controls: A to turn on, B to turn off
//        if (gamepad1.a) {
//            mechanismsActive = true;
//        } else if (gamepad1.b) {
//            mechanismsActive = false;
//        }
//
//
//        if (gamepad1.rightTriggerWasPressed()) {
//            targetRpm += 50.0;
//        }
//        if (gamepad1.leftTriggerWasPressed()) {
//            targetRpm -= 50.0;
//        }
//
//        // Keep RPM within a safe operating window (0 to 6000 RPM)
//        targetRpm = Math.max(0.0, Math.min(6000.0, targetRpm));
//
//        // 3. Run Subsystems
//        if (mechanismsActive) {
//            intake.loop(true, false);
//            shooter.loop(targetRpm);
//        } else {
//            intake.loop(false, false);
//            shooter.loop(0.0);
//        }
//
//        // 4. Telemetry
//        telemetry.addLine("=== SHOOTER RPM TUNER ===");
//        telemetry.addData("Status", mechanismsActive ? "RUNNING" : "STOPPED");
//        telemetry.addData("Target RPM", "%.1f", targetRpm);
//        telemetry.update();
//    }
//
//    @Override
//    public void stop() {
//        intake.loop(false, false);
//        shooter.loop(0.0);
//    }
//}