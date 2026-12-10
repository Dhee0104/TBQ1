// Adapted from Priyam's code for this seasons robot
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

// @Config exposes public static fields to FTC Dashboard for live tuning without recompiling
@Config
public class flywheel {
    // Hardware references for the flywheel motor and the Control Hub used for battery voltage reads
    private final DcMotorEx motor;
    private final LynxModule controlHub;

    // Feedback + feedforward velocity controller and distance-to-RPM lookup table
    private final PIDFController pidfController;
    private final InterpLUT distanceToVelocityLUT;

    // Encoder ticks per motor revolution (e.g., goBILDA 28 PPR motor) and ticks/sec -> RPM factor
    private static final double TICKS_PER_REV = 28.0;
    private static final double RPM_CONVERSION = 60.0 / TICKS_PER_REV;

    // RPM deficit threshold above which full power (1.0) is applied instead of PIDF
    public static double BANG_BANG_THRESHOLD = 300;

    // Tunable PIDF gains (exposed to FTC Dashboard via @Config)
    public static double kP = 0.0025;
    public static double kI = 0.0000;
    public static double kD = 0.0;
    public static double kF = 0.00021;

    // Homeostasis KalmanFilter parameters (tunable on FTC Dashboard)
    public static double Q = 0.25; // Process noise covariance (model uncertainty)
    public static double R = 7.0;  // Measurement noise covariance (encoder velocity noise)
    public static int N = 5;       // Filter window/order parameter

    // Filtered RPM estimator to smooth noisy encoder velocity readings
    private KalmanFilter filter;

    // State tracking variables for RPM, motor power, and write deduplication
    private double targetRPM = 0.0;
    private double rawRPM = 0.0;
    private double currentRPM = 0.0;
    private double powerOutput = 0.0;
    private double lastPowerOutput = -999.0;

    // Throttle Control Hub voltage polling to every 150 ms to avoid excessive bus overhead
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private double cachedVoltage = 12.0;

    /**
     * Constructs the flywheel subsystem, sets motor direction/behavior, and initializes
     * the PIDF controller, Kalman filter, and distance-to-RPM lookup table.
     */
    public flywheel(DcMotorEx motor, LynxModule controlHub) {
        this.motor = motor;
        this.controlHub = controlHub;

        // Forward spin direction and FLOAT zero-power behavior so the heavy flywheel coasts smoothly
        this.motor.setDirection(DcMotor.Direction.FORWARD);
        this.motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // Initialize control/filtering utilities and populate the LUT
        this.pidfController = new PIDFController(kP, kI, kD, kF);
        this.filter = new KalmanFilter(Q, R, N);
        this.distanceToVelocityLUT = new InterpLUT();
        setupLookupTable();
    }

    /**
     * Populates the interpolated lookup table mapping shot distance (inches) to target flywheel RPM.
     */
    private void setupLookupTable() {
        distanceToVelocityLUT.add(43.3, 3000.0);
        distanceToVelocityLUT.add(48.0, 3250.0);
        distanceToVelocityLUT.add(60.0, 3800.0);
        distanceToVelocityLUT.add(72.0, 4500.0);
        distanceToVelocityLUT.createLUT();
    }

    /**
     * Resets the encoder and clears controller/filter/output state at the start of an OpMode.
     */
    public void init() {
        // Reset encoder counts and run without built-in SDK motor PID so custom control runs directly
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Reset PIDF integrator/derivative state, filter instance, and cached motor power
        pidfController.reset();
        filter = new KalmanFilter(Q, R, N);
        lastPowerOutput = -999.0;
    }

    /**
     * Match loop: clamps target distance to the calibrated LUT range and runs velocity control.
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

        // Convert encoder ticks/sec to raw RPM, then smooth with the Kalman filter
        rawRPM = motor.getVelocity() * RPM_CONVERSION;
        currentRPM = filter.estimate(rawRPM);

        // Stop the flywheel if target RPM is zero or negative
        if (targetRPM <= 0.0) {
            end();
            return;
        }

        // Refresh cached battery voltage every 150 ms (or if uninitialized/invalid)
        if (voltageTimer.milliseconds() > 150.0 || cachedVoltage <= 0.0) {
            cachedVoltage = controlHub.getInputVoltage(VoltageUnit.VOLTS);
            voltageTimer.reset();
        }

        double error = targetRPM - currentRPM;

        if (error > BANG_BANG_THRESHOLD) {
            // Full-power boost when RPM drops more than BANG_BANG_THRESHOLD below target
            powerOutput = 1.0;
            pidfController.reset(); // Prevent integral windup during full-throttle spin-up
        } else {
            // Normal PIDF + 12V compensation once within threshold of target
            pidfController.setPIDF(kP, kI, kD, kF);
            double rawOutput = pidfController.calculate(currentRPM, targetRPM);

            // Scale output relative to a 12V nominal reference so response stays consistent as battery sags
            double voltageScale = (cachedVoltage > 0.0) ? (12.0 / cachedVoltage) : 1.0;
            powerOutput = Range.clip(rawOutput * voltageScale, -1.0, 1.0);
        }

        // Only send a new motor power command when change exceeds deadband (0.001)
        if (Math.abs(powerOutput - lastPowerOutput) > 0.001) {
            motor.setPower(powerOutput);
            lastPowerOutput = powerOutput;
        }
    }

    /**
     * Stops the flywheel motor and resets targets, controller state, and filter.
     */
    public void end() {
        targetRPM = 0.0;
        powerOutput = 0.0;
        pidfController.reset();
        filter = new KalmanFilter(Q, R, N);

        // Avoid redundant setPower(0.0) calls if already stopped
        if (lastPowerOutput != 0.0) {
            motor.setPower(0.0);
            lastPowerOutput = 0.0;
        }
    }

    /**
     * Updates static PIDF gain fields and syncs them to the active PIDFController instance.
     */
    public void setGains(double kp, double ki, double kd, double kf) {
        flywheel.kP = kp;
        flywheel.kI = ki;
        flywheel.kD = kd;
        flywheel.kF = kf;
        pidfController.setPIDF(kp, ki, kd, kf);
    }

    /**
     * Returns true if the flywheel is active and its filtered RPM is within tolerance of targetRPM.
     */
    public boolean isAtTargetRPM(double toleranceRPM) {
        if (targetRPM <= 0.0) return false;
        return Math.abs(targetRPM - currentRPM) <= toleranceRPM;
    }

    // Telemetry and state getters
    public double getTargetRPM() { return targetRPM; }
    public double getRawRPM() { return rawRPM; }
    public double getCurrentRPM() { return currentRPM; }
    public double getPowerOutput() { return powerOutput; }
}