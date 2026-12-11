/*
 * ============================================================================
 * TODO: READ - TURRET COORDINATE SYSTEM, SHOOTER ORIENTATION & BLIND SPOT
 * ============================================================================
 * Adapted from Priyam's code for this seasons robot
 *
 * 1. FIELD & ROBOT COORDINATE SYSTEM:
 *    - Field coordinates (X, Y in inches) use standard atan2(dY, dX) to compute
 *      `fieldAngle`, the angle from the robot to the goal in field space.
 *    - `robotPose.getHeading(AngleUnit.DEGREES)` is the robot's current heading
 *      on the field. Subtracting `heading` from `fieldAngle` converts the goal
 *      direction from field-relative to robot-relative.
 *    - IMPORTANT: imagine the front of the robot facing +x on the coordinate plane. Begin the unit circle from there.
 *      the mechanical center is at 180 degrees (-x). The range is from 5 degrees from x axis all the way to 355 degrees.
 *      blind spot from 355 degrees to 5 degrees (counter clockwise)
 *
 * 2. SHOOTER / TURRET POSITIONING & ZERO/CENTER CONVENTION:
 *    - The turret's mechanical center (`CENTER_DEG = 180.0`, servo position `0.5`)
 *      is oriented toward the BACK of the robot (180° relative to straight ahead).
 *    - Because `0.5` (180°) points straight backward, `loop()` adds `+ 180.0`
 *      when translating `(fieldAngle - heading)` into the turret's angle space
 *      so that a target directly behind the robot maps near 180° (servo ~0.5).
 *    - Both `servo1` and `servo2` drive the turret in unison using the same
 *      commanded position (confirm mechanically whether one needs inversion).
 *
 * 3. FRONT BLIND SPOT & TRAVEL LIMITS:
 *    - The turret has a `350.0°` total range (`±175.0°` around `180°`), spanning
 *      from `5°` to `355°` in turret angle space.
 *    - This leaves a `10°` dead/blind zone (`-5°` to `+5°` around `0°` / straight
 *      front of the robot, or opposite the 180° center depending on convention)
 *      that the turret cannot physically reach without wrapping or clamping.
 *    - `setAngle()` clamps any target outside `±175°` to the nearest hard stop,
 *      which can hold the turret at its limit rather than sweeping the long way
 *      around—verify whether clamping or path/wrap behavior is desired when
 *      the goal enters the blind spot.
 * ============================================================================
 */
package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

public class turret {
    // Dual turret servos cast to ServoImplEx so custom PWM pulse widths can be configured
    private final ServoImplEx servo1;
    private final ServoImplEx servo2;

    // Tracks the most recently requested turret angle in degrees
    private double currentTargetAngleDeg = 180.0;

    // Tracks the last written servo position [0.0..1.0]; initialized to -1.0 to force first write
    private double lastServoPos = -1.0;

    // Center angle (180° = straight backward on the robot) corresponding to servo position 0.5
    private static final double CENTER_DEG = 180.0;

    // Total mechanical sweep range of the turret (350° out of 360°, leaving a 10° blind spot)
    private static final double TOTAL_RANGE_DEG = 350.0;

    // Maximum allowed offset in either direction from CENTER_DEG (±175°)
    private static final double HALF_RANGE_DEG = TOTAL_RANGE_DEG / 2.0; // 175°

    /**
     * Initializes the turret subsystem with two servos and configures their PWM pulse range.
     */
    public turret(Servo servo1, Servo servo2) {
        this.servo1 = (ServoImplEx) servo1;
        this.servo2 = (ServoImplEx) servo2;

        // Configure 500–2500 us PWM pulse widths for extended/standard servo travel
        PwmControl.PwmRange pwmRange = new PwmControl.PwmRange(500, 2500);
        this.servo1.setPwmRange(pwmRange);
        this.servo2.setPwmRange(pwmRange);
    }

    /**
     * Hook for OpMode initialization routines if needed.
     */
    public void init() {
    }

    /**
     * Converts a target angle (in turret angle space) into a clamped servo position and writes
     * it to both servos only if the change exceeds the deadband threshold.
     */
    public void setAngle(double targetAngleDeg) {
        this.currentTargetAngleDeg = targetAngleDeg;

        // 1. Compute signed angular offset from the 180° center, wrapped into [-180°, 180°]
        double relative = wrapDegrees(targetAngleDeg - CENTER_DEG);

        // 2. Clamp offset to physical travel limits (±175°), keeping the turret out of the 10° blind spot
        relative = Math.max(-HALF_RANGE_DEG, Math.min(HALF_RANGE_DEG, relative));

        // 3. Map [-175°, +175°] linearly onto [0.0, 1.0] (with 0° offset -> 0.5, and invert sign)
        double servoPosition = 0.5 - (relative / TOTAL_RANGE_DEG);

        // Guard against floating-point rounding just outside [0.0, 1.0]
        servoPosition = Math.max(0.0, Math.min(1.0, servoPosition));

        // 4. Deadband filter: skip I2C/PWM writes for tiny jitter smaller than 0.0005
        if (Math.abs(servoPosition - lastServoPos) > 0.0005) {
            servo1.setPosition(servoPosition);
            servo2.setPosition(servoPosition);
            lastServoPos = servoPosition;
        }
    }

    /**
     * Updates turret aim each control loop to point at `goalPose` given the current `robotPose`.
     * Returns the latest commanded servo position.
     */
    public double loop(Pose2D robotPose, Pose2D goalPose) {
        // Vector from the robot to the goal in field inches
        double dX = goalPose.getX(DistanceUnit.INCH) - robotPose.getX(DistanceUnit.INCH);
        double dY = goalPose.getY(DistanceUnit.INCH) - robotPose.getY(DistanceUnit.INCH);

        // Angle from robot to goal in field coordinates (degrees)
        double fieldAngle = Math.toDegrees(Math.atan2(dY, dX));

        // Current robot heading in field coordinates (degrees)
        double heading = robotPose.getHeading(AngleUnit.DEGREES);

        // Convert to robot-relative angle and shift by +180° because turret center (0.5) faces rear
        double relative = wrapDegrees(fieldAngle - heading + 180.0);

        // Apply offset relative to the 180° turret center
        setAngle(CENTER_DEG + relative);

        return lastServoPos;
    }

    public double setAngleDYDX(double dY, double dX) {
        // Vector from the robot to the goal in field inches


        // Angle from robot to goal in field coordinates (degrees)
        double fieldAngle = Math.toDegrees(Math.atan2(dY, dX));

        // Current robot heading in field coordinates (degrees)


        // Convert to robot-relative angle and shift by +180° because turret center (0.5) faces rear
        double relative = wrapDegrees(fieldAngle + 180.0);

        // Apply offset relative to the 180° turret center
        setAngle(CENTER_DEG + relative);

        return lastServoPos;
    }

    /**
     * Hook for OpMode stop/cleanup routines if needed.
     */
    public void end() {
    }

    /**
     * Returns the last target angle passed into setAngle().
     */
    public double getCurrentTargetAngle() {
        return currentTargetAngleDeg;
    }

    /**
     * Wraps any angle in degrees into the [-180.0, 180.0] interval.
     */
    private double wrapDegrees(double angle) {
        while (angle > 180.0) angle -= 360.0;
        while (angle < -180.0) angle += 360.0;
        return angle;
    }
}