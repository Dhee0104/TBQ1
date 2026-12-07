package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.controller.PIDFController;
import com.seattlesolvers.solverslib.util.InterpLUT;

public class flywheel {
    private final DcMotorEx motor;
    private final VoltageSensor voltageSensor;
    private final PIDFController pidfController;
    private final InterpLUT distanceToVelocityLUT;

    private static final double TICKS_PER_REV = 28.0; // GoBILDA 1:1 (6000 RPM bare motor)
    private static final double RPM_CONVERSION = 60.0 / TICKS_PER_REV;

    // PIDF Gains (tune these on FTC Dashboard)
    public static double kP = 0.0004;
    public static double kI = 0.00005;
    public static double kD = 0.0;
    public static double kF = 0.000167; // ~1.0 / 6000 RPM

    private double targetRPM = 0.0;
    private double currentRPM = 0.0;
    private double powerOutput = 0.0;
    private double lastPowerOutput = -999.0;

    private final ElapsedTime voltageTimer = new ElapsedTime();
    private double cachedVoltage = 12.0;

    public flywheel(DcMotorEx motor, VoltageSensor voltageSensor) {
        this.motor = motor;
        this.voltageSensor = voltageSensor;
        this.motor.setDirection(DcMotor.Direction.FORWARD);
        this.motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // SolversLib PIDFController handles P, I, D, and F (kF * setPoint) internally
        this.pidfController = new PIDFController(kP, kI, kD, kF);
        this.pidfController.setTolerance(30.0); // Default ±30 RPM ready-to-fire tolerance

        this.distanceToVelocityLUT = new InterpLUT();
        setupLookupTable();
    }

    private void setupLookupTable() {
        distanceToVelocityLUT.add(24.0, 2400.0);
        distanceToVelocityLUT.add(36.0, 2800.0);
        distanceToVelocityLUT.add(48.0, 3250.0);
        distanceToVelocityLUT.add(60.0, 3800.0);
        distanceToVelocityLUT.add(72.0, 4500.0);
        distanceToVelocityLUT.createLUT();
    }

    public void init() {
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        pidfController.reset();
        lastPowerOutput = -999.0;
    }

    /**
     * Match loop: looks up target RPM from distance LUT.
     */
    public void loop(double distance) {
        double clampedDistance = Range.clip(distance, 24.0, 72.0);
        loopTargetRPM(distanceToVelocityLUT.get(clampedDistance));
    }

    /**
     * Direct RPM loop using SolversLib PIDFController + 12V battery compensation.
     */
    public void loopTargetRPM(double rpm) {
        this.targetRPM = rpm;
        currentRPM = motor.getVelocity() * RPM_CONVERSION;

        if (targetRPM <= 0.0) {
            end();
            return;
        }

        // Sync gains every loop so live FTC Dashboard changes apply immediately
        pidfController.setPIDF(kP, kI, kD, kF);

        // SolversLib calculates (kP * error) + (kI * integral) + (kD * derivative) + (kF * targetRPM)
        double rawOutput = pidfController.calculate(currentRPM, targetRPM);

        // Cached 12V battery compensation
        if (voltageTimer.milliseconds() > 150.0 || cachedVoltage <= 0.0) {
            cachedVoltage = voltageSensor.getVoltage();
            voltageTimer.reset();
        }
        double voltageScale = (cachedVoltage > 0.0) ? (12.0 / cachedVoltage) : 1.0;

        powerOutput = Range.clip(rawOutput * voltageScale, 0.0, 1.0);

        if (Math.abs(powerOutput - lastPowerOutput) > 0.001) {
            motor.setPower(powerOutput);
            lastPowerOutput = powerOutput;
        }
    }

    public void end() {
        targetRPM = 0.0;
        powerOutput = 0.0;
        pidfController.reset();
        if (lastPowerOutput != 0.0) {
            motor.setPower(0.0);
            lastPowerOutput = 0.0;
        }
    }

    public void setGains(double kp, double ki, double kd, double kf) {
        flywheel.kP = kp;
        flywheel.kI = ki;
        flywheel.kD = kd;
        flywheel.kF = kf;
        pidfController.setPIDF(kp, ki, kd, kf);
    }


    public boolean isAtTargetRPM(double toleranceRPM) {
        if (targetRPM <= 0.0) return false;
        pidfController.setTolerance(toleranceRPM);
        return pidfController.atSetPoint();
    }

    public double getTargetRPM() { return targetRPM; }
    public double getCurrentRPM() { return currentRPM; }
    public double getPowerOutput() { return powerOutput; }
}
