package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.arcrobotics.ftclib.controller.PIDFController;
import org.firstinspires.ftc.teamcode.InterpolatingTreeMap;

public class flywheel {
    private final DcMotorEx motor;
    private final VoltageSensor voltageSensor;
    private final PIDFController pidController;
    private final InterpolatingTreeMap distanceToVelocityTable;

    private static final double TICKS_PER_REV = 28.0; // GoBILDA 1:1
    private static final double SECONDS_PER_MINUTE = 60.0;
    private static final double RPM_CONVERSION_FACTOR = SECONDS_PER_MINUTE / TICKS_PER_REV;

    // Velocity feedforward gains (tune these before PID!)
    private double kV; // Power per RPM (e.g., ~1.0 / 6000.0 = 0.000167)
    private double kS; // Minimum power to overcome static friction (e.g., ~0.02 - 0.05)

    private double targetRPM = 0.0;
    private double currentRPM = 0.0;
    private double powerOutput = 0.0;
    private double lastPowerOutput = -999.0;
    private final com.qualcomm.robotcore.util.ElapsedTime voltageTimer = new com.qualcomm.robotcore.util.ElapsedTime();
    private double cachedVoltage = 12.0;

    public flywheel(DcMotorEx motor, VoltageSensor voltageSensor, double kp, double ki, double kd, double kv, double ks) {
        this.motor = motor;
        this.voltageSensor = voltageSensor;
        this.motor.setDirection(DcMotor.Direction.FORWARD);
        this.motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // Prevents harsh braking when stopping

        this.kV = kv;
        this.kS = ks;

        // Set FTCLib's built-in kF to 0 since we calculate velocity feedforward manually
        this.pidController = new PIDFController(kp, ki, kd, 0.0);

        this.distanceToVelocityTable = new InterpolatingTreeMap();
        setupLookupTable();
    }

    private void setupLookupTable() {
        distanceToVelocityTable.put(24.0, 2400.0);
        distanceToVelocityTable.put(36.0, 2800.0);
        distanceToVelocityTable.put(48.0, 3250.0);
        distanceToVelocityTable.put(60.0, 3800.0);
        distanceToVelocityTable.put(72.0, 4500.0);
    }

    public void init() {
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        // MUST use RUN_WITHOUT_ENCODER so the Hub's internal PID doesn't fight your custom PID
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        pidController.reset();
        lastPowerOutput = -999.0;
    }

    /**
     * Update gains on the fly (used by tuner or FTC Dashboard).
     */
    public void setGains(double kp, double ki, double kd, double kv, double ks) {
        this.pidController.setPIDF(kp, ki, kd, 0.0);
        this.kV = kv;
        this.kS = ks;
    }

    /**
     * Match loop: looks up target RPM from distance table and runs control loop.
     */
    public void loop(double distance) {
        double clampedDistance = Math.max(24.0, Math.min(72.0, distance));
        double desiredRPM = distanceToVelocityTable.getInterpolated(clampedDistance);
        loopTargetRPM(desiredRPM);
    }

    /**
     * Direct RPM loop: runs control loop for an explicit target RPM.
     */
    public void loopTargetRPM(double rpm) {
        this.targetRPM = rpm;

        // Read native velocity (safe up to ~70,000 RPM on a 28-tick encoder)
        double ticksPerSec = motor.getVelocity();
        currentRPM = ticksPerSec * RPM_CONVERSION_FACTOR;

        if (targetRPM <= 0.0) {
            end();
            return;
        }

        // 1. Calculate Velocity Feedforward (scales linearly with targetRPM)
        double feedforward = kS + (targetRPM * kV);

        // 2. Calculate PID correction
        double pid = pidController.calculate(currentRPM, targetRPM);

        // 3. Combine and compensate for battery voltage (normalized to 12V)
        if (voltageTimer.milliseconds() > 150.0 || cachedVoltage <= 0.0) {
            cachedVoltage = voltageSensor.getVoltage();
            voltageTimer.reset();
        }
        double voltageScale = (cachedVoltage > 0.0) ? (12.0 / cachedVoltage) : 1.0;

        powerOutput = (feedforward + pid) * voltageScale;

        // Clamp between 0.0 and 1.0 so it never reverses
        powerOutput = Math.max(0.0, Math.min(1.0, powerOutput));

        if (Math.abs(powerOutput - lastPowerOutput) > 0.001) {
            motor.setPower(powerOutput);
            lastPowerOutput = powerOutput;
        }

    }

    public void end() {
        targetRPM = 0.0;
        powerOutput = 0.0;
        pidController.reset();
        if (lastPowerOutput != 0.0) {
            motor.setPower(0.0);
            lastPowerOutput = 0.0;
        }
    }

    // Check if flywheel is within tolerance before firing
    public boolean isAtTargetRPM(double toleranceRPM) {
        return targetRPM > 0 && Math.abs(targetRPM - currentRPM) <= toleranceRPM;
    }

    public double getTargetRPM() { return targetRPM; }
    public double getCurrentRPM() { return currentRPM; }
    public double getPowerOutput() { return powerOutput; }
}
