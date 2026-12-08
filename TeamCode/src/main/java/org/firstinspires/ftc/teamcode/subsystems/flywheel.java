package org.firstinspires.ftc.teamcode.subsystems;

import com.ThermalEquilibrium.homeostasis.Filters.FilterAlgorithms.KalmanFilter;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.controller.PIDFController;
import com.seattlesolvers.solverslib.util.InterpLUT;

import org.firstinspires.ftc.robotcore.external.navigation.VoltageUnit;

@Config
public class flywheel {
    private final DcMotorEx motor;
    private final LynxModule controlHub;
    private final PIDFController pidfController;
    private final InterpLUT distanceToVelocityLUT;

    private static final double TICKS_PER_REV = 28.0;
    private static final double RPM_CONVERSION = 60.0 / TICKS_PER_REV;

    public static double BANG_BANG_THRESHOLD = 80.0;
    public static double kP = 0.0012;
    public static double kI = 0.0000;
    public static double kD = 0.0;
    public static double kF = 0.0002;

    // Homeostasis KalmanFilter parameters (tunable on FTC Dashboard)
    public static double Q = 0.25;
    public static double R = 7.0;
    public static int N = 5;

    private KalmanFilter filter;

    private double targetRPM = 0.0;
    private double rawRPM = 0.0;
    private double currentRPM = 0.0;
    private double powerOutput = 0.0;
    private double lastPowerOutput = -999.0;

    private final ElapsedTime voltageTimer = new ElapsedTime();
    private double cachedVoltage = 12.0;

    public flywheel(DcMotorEx motor, LynxModule controlHub) {
        this.motor = motor;
        this.controlHub = controlHub;
        this.motor.setDirection(DcMotor.Direction.FORWARD);
        this.motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        this.pidfController = new PIDFController(kP, kI, kD, kF);
        this.filter = new KalmanFilter(Q, R, N);
        this.distanceToVelocityLUT = new InterpLUT();
        setupLookupTable();
    }

    private void setupLookupTable() {
        distanceToVelocityLUT.add(43.3, 3000.0);
        distanceToVelocityLUT.add(48.0, 3250.0);
        distanceToVelocityLUT.add(60.0, 3800.0);
        distanceToVelocityLUT.add(72.0, 4500.0);
        distanceToVelocityLUT.createLUT();
    }

    public void init() {
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        pidfController.reset();
        filter = new KalmanFilter(Q, R, N);
        lastPowerOutput = -999.0;
    }

    /**
     * Match loop: looks up target RPM from distance LUT.
     */
    public void loop(double distance) {
        double clampedDistance = Range.clip(distance, 43.3, 72.0);
        loopTargetRPM(distanceToVelocityLUT.get(clampedDistance));
    }

    /**
     * Direct RPM loop using Homeostasis KalmanFilter + Bang-Bang Boost + SolversLib PIDF + 12V compensation.
     */
    public void loopTargetRPM(double rpm) {
        this.targetRPM = rpm;
        rawRPM = motor.getVelocity() * RPM_CONVERSION;
        currentRPM = filter.estimate(rawRPM);

        if (targetRPM <= 0.0) {
            end();
            return;
        }

        // Read directly from the Control Hub every 150ms
        if (voltageTimer.milliseconds() > 150.0 || cachedVoltage <= 0.0) {
            cachedVoltage = controlHub.getInputVoltage(VoltageUnit.VOLTS);
            voltageTimer.reset();
        }

        double error = targetRPM - currentRPM;

        if (error > BANG_BANG_THRESHOLD) {
            // Full-power boost when RPM drops more than BANG_BANG_THRESHOLD below target
            powerOutput = 1.0;
            pidfController.reset();
        } else {
            // Normal PIDF + 12V compensation once within threshold of target
            pidfController.setPIDF(kP, kI, kD, kF);
            double rawOutput = pidfController.calculate(currentRPM, targetRPM);
            double voltageScale = (cachedVoltage > 0.0) ? (12.0 / cachedVoltage) : 1.0;
            powerOutput = Range.clip(rawOutput * voltageScale, 0.0, 1.0);
        }

        if (Math.abs(powerOutput - lastPowerOutput) > 0.001) {
            motor.setPower(powerOutput);
            lastPowerOutput = powerOutput;
        }
    }

    public void end() {
        targetRPM = 0.0;
        powerOutput = 0.0;
        pidfController.reset();
        filter = new KalmanFilter(Q, R, N);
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
        return Math.abs(targetRPM - currentRPM) <= toleranceRPM;
    }

    public double getTargetRPM() { return targetRPM; }
    public double getRawRPM() { return rawRPM; }
    public double getCurrentRPM() { return currentRPM; }
    public double getPowerOutput() { return powerOutput; }
}
