package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.arcrobotics.ftclib.controller.PIDFController;
import org.firstinspires.ftc.teamcode.InterpolatingTreeMap;

public class flywheel {
    private final DcMotorEx motor;

    private final PIDFController pidfController;
    private final InterpolatingTreeMap distanceToVelocityTable;

    private static final double TICKS_PER_REV = 28.0; // GoBILDA 1:1
    // Pre-calculate conversion factor to replace division with multiplication in the loop
    private static final double SECONDS_PER_MINUTE = 60.0;
    private static final double RPM_CONVERSION_FACTOR = SECONDS_PER_MINUTE / TICKS_PER_REV;

    private double targetRPM = 0.0;
    private double currentRPM = 0.0;
    private double powerOutput = 0.0;

    // Power caching to prevent flooding the USB bus every loop cycle
    private double lastPowerOutput = -999.0;

    public flywheel(DcMotorEx motor, double kp, double ki, double kd, double kf) {
        this.motor = motor;
        this.motor.setDirection(DcMotor.Direction.FORWARD);

        // Initialize FTCLib PIDF Controller
        this.pidfController = new PIDFController(kp, ki, kd, kf);

        // Initialize our standalone Interpolating TreeMap (Distance -> Target RPM)
        this.distanceToVelocityTable = new InterpolatingTreeMap();
        setupLookupTable();
    }

    /**
     * Populate calibration points: Key = Distance (inches), Value = Target RPM
     */
    private void setupLookupTable() {
        distanceToVelocityTable.put(24.0, 2400.0);
        distanceToVelocityTable.put(36.0, 2800.0);
        distanceToVelocityTable.put(48.0, 3250.0);
        distanceToVelocityTable.put(60.0, 3800.0);
        distanceToVelocityTable.put(72.0, 4500.0);
    }

    /**
     * Call this in the OpMode's init() method.
     */
    public void init() {
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        pidfController.reset();
        lastPowerOutput = -999.0;
    }

    /**
     * Call this repeatedly in the OpMode's loop() method.
     *
     * @param distance The current distance to the target
     */
    public void loop(double distance) {
        // 1. Look up target RPM from our lookup table based on distance
        targetRPM = distanceToVelocityTable.getInterpolated(distance);

        // 2. Read native motor velocity (ticks/sec) and convert to RPM using pre-multiplication
        double ticksPerSec = motor.getVelocity();
        currentRPM = ticksPerSec * RPM_CONVERSION_FACTOR;

        // 3. Calculate PIDF output
        powerOutput = pidfController.calculate(currentRPM, targetRPM);

        // 4. Apply power to the motor only if the change exceeds a tiny delta (reduces USB bus traffic)
        if (Math.abs(powerOutput - lastPowerOutput) > 0.001) {
            motor.setPower(powerOutput);
            lastPowerOutput = powerOutput;
        }
    }

    /**
     * Call this in the OpMode's stop() or end() method.
     */
    public void end() {
        motor.setPower(0);
        lastPowerOutput = -999.0;
    }

    // Getters for telemetry debugging
    public double getTargetRPM() { return targetRPM; }
    public double getCurrentRPM() { return currentRPM; }
    public double getPowerOutput() { return powerOutput; }
}