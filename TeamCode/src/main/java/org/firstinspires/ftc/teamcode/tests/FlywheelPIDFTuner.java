package org.firstinspires.ftc.teamcode.tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.flywheel;
import org.firstinspires.ftc.teamcode.subsystems.intake;

import java.util.List;

/**
 * =====================================================================
 * SINGLE-MOTOR FLYWHEEL RPM VELOCITY FEEDFORWARD + PID TUNER
 * =====================================================================
 * CONTROLS EXPLANATION:
 *  - Triggers (L / R)   : Decrease / Increase Target RPM (-50 / +50)
 *  - D-Pad Left / Right : Cycle parameters (Kv -> Ks -> Kp -> Ki -> Kd)
 *  - D-Pad Up / Down    : Increase / Decrease active step magnitude
 *  - Bumpers (L / R)    : Subtract (-) or Add (+) magnitude to active gain
 *  - Button A           : Enable flywheel control loop
 *  - Button B           : Stop flywheel
 *  - Button X / Y       : Turn intake ON / OFF (for shot recovery testing)
 * =====================================================================
 */
@TeleOp(name = "Single Motor Flywheel Tuner", group = "Tuning")
public class FlywheelPIDFTuner extends OpMode {

    private flywheel shooterFlywheel;
    private intake in;
    private VoltageSensor voltageSensor;

    // Tuning Parameters (Start with PID = 0 and tune Kv & Ks first!)
    private double targetRPM = 2500.0;
    private double kv = 0.000167; // ~1.0 / 6000 RPM starting point
    private double ks = 0.025;    // Static friction starting point
    private double kp = 0.0;
    private double ki = 0.0;
    private double kd = 0.0;

    private boolean motorEnabled = false;
    private boolean intakeonoff = false;

    // Parameter selection (Kv, Ks, Kp, Ki, Kd)
    private int selectedParamIndex = 0;
    private final String[] paramNames = {"Kv", "Ks", "Kp", "Ki", "Kd"};

    // Magnitude step sizes
    private final double[] magnitudes = {0.000001, 0.00001, 0.0001, 0.001, 0.01, 0.1};
    private int magnitudeIndex = 1; // Starts at 0.00001

    private List<LynxModule> allHubs;
    private ElapsedTime loopTimer = new ElapsedTime();

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        DcMotorEx motor = hardwareMap.get(DcMotorEx.class, "flywheelMotor");
        voltageSensor = hardwareMap.voltageSensor.iterator().next();

        shooterFlywheel = new flywheel(motor, voltageSensor, kp, ki, kd, kv, ks);
        shooterFlywheel.init();

        DcMotorEx intakemotr = hardwareMap.get(DcMotorEx.class, "in");
        in = new intake(intakemotr);

        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule module : allHubs) {
            module.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        telemetry.addData("Status", "Initialized. Press A to Start, B to Stop.");
        telemetry.update();
    }

    @Override
    public void start() {
        loopTimer.reset();
    }

    @Override
    public void loop() {
        double loopTimeMs = loopTimer.milliseconds();
        loopTimer.reset();
        double loopHz = (loopTimeMs > 0) ? (1000.0 / loopTimeMs) : 0;

        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }

        // 1. Handle Gamepad Inputs
        handleInputs();

        // 2. Push updated gains into flywheel and run
        shooterFlywheel.setGains(kp, ki, kd, kv, ks);
        if (motorEnabled) {
            shooterFlywheel.loopTargetRPM(targetRPM);
        } else {
            shooterFlywheel.end();
        }

        // 3. Intake toggle for testing recovery under load
        if (gamepad1.xWasPressed()) {
            intakeonoff = true;
        }
        if (gamepad1.yWasPressed()) {
            intakeonoff = false;
        }
        double cur = in.loop(intakeonoff, false);

        // 4. Telemetry Dashboard
        double currentRPM = shooterFlywheel.getCurrentRPM();
        double activeTarget = motorEnabled ? shooterFlywheel.getTargetRPM() : 0.0;

        telemetry.addLine("=== SINGLE MOTOR FLYWHEEL TUNER ===");
        telemetry.addData("Motor Status", motorEnabled ? "RUNNING" : "STOPPED (Press A)");
        telemetry.addData("Battery Voltage", "%.2f V", voltageSensor.getVoltage());
        telemetry.addData("Preset RPM", "%.1f", targetRPM);
        telemetry.addData("RPM Error", "%.1f", activeTarget - currentRPM);
        telemetry.addData("Power Output", "%.4f", shooterFlywheel.getPowerOutput());
        telemetry.addData("Ready to Fire (±30 RPM)", shooterFlywheel.isAtTargetRPM(30.0));
        telemetry.addLine("----------------------------------------");
        telemetry.addData("Active Step Magnitude", "%.6f", magnitudes[magnitudeIndex]);

        for (int i = 0; i < paramNames.length; i++) {
            String prefix = (i == selectedParamIndex) ? " --> [ACTIVE] " : "      ";
            telemetry.addData(prefix + paramNames[i], String.format("%.6f", getGainValue(i)));
        }

        telemetry.addLine("----------------------------------------");
        telemetry.addLine("CONTROLS: Triggers = RPM | A = Start | B = Stop | X/Y = Intake");
        telemetry.addLine("          DPad L/R = Select Gain | DPad U/D = Step Size | Bumpers = -/+");

        // Raw numeric values for FTC Dashboard live graphing
        telemetry.addData("Target RPM", activeTarget);
        telemetry.addData("Current RPM", currentRPM);
        telemetry.addData("intake current", cur);
        telemetry.addData("Loop Time", "%.2f ms (%.0f Hz)", loopTimeMs, loopHz);
        telemetry.update();
    }

    @Override
    public void stop() {
        shooterFlywheel.end();
    }

    private void handleInputs() {
        if (gamepad1.aWasPressed()) {
            motorEnabled = true;
        }
        if (gamepad1.bWasPressed()) {
            motorEnabled = false;
        }

        if (gamepad1.rightTriggerWasPressed()) {
            targetRPM = Math.min(6000.0, targetRPM + 50);
        }
        if (gamepad1.leftTriggerWasPressed()) {
            targetRPM = Math.max(0.0, targetRPM - 50);
        }

        if (gamepad1.dpadLeftWasPressed()) {
            selectedParamIndex = (selectedParamIndex - 1 + paramNames.length) % paramNames.length;
        }
        if (gamepad1.dpadRightWasPressed()) {
            selectedParamIndex = (selectedParamIndex + 1) % paramNames.length;
        }

        if (gamepad1.dpadUpWasPressed()) {
            magnitudeIndex = Math.min(magnitudes.length - 1, magnitudeIndex + 1);
        }
        if (gamepad1.dpadDownWasPressed()) {
            magnitudeIndex = Math.max(0, magnitudeIndex - 1);
        }

        double currentMag = magnitudes[magnitudeIndex];
        if (gamepad1.rightBumperWasPressed()) {
            adjustActiveGain(currentMag);
        }
        if (gamepad1.leftBumperWasPressed()) {
            adjustActiveGain(-currentMag);
        }
    }

    private void adjustActiveGain(double delta) {
        switch (selectedParamIndex) {
            case 0: kv = Math.max(0, kv + delta); break;
            case 1: ks = Math.max(0, ks + delta); break;
            case 2: kp = Math.max(0, kp + delta); break;
            case 3: ki = Math.max(0, ki + delta); break;
            case 4: kd = Math.max(0, kd + delta); break;
        }
    }

    private double getGainValue(int index) {
        switch (index) {
            case 0: return kv;
            case 1: return ks;
            case 2: return kp;
            case 3: return ki;
            case 4: return kd;
            default: return 0.0;
        }
    }
}
