package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/*
 * Turret angle space: 0 = straight forward = center. Positive angle = CCW (top view).
 * Robot frame: +x forward, +y left. Blind spot is at the back.
 */
public class turret {
    // ===== CALIBRATE THESE ON THE ROBOT =====
    // Turret degrees actually travelled from servo position 0.0 to 1.0. MEASURE IT.
    private static final double SERVO_SPAN_DEG = 350.0;
    // Servo position at which the turret points exactly forward.
    private static final double CENTER_POS = 0.5;
    // Turret pivot location relative to the point your odometry reports (inches).
    private static final double PIVOT_FORWARD_IN = 0.0;
    private static final double PIVOT_LEFT_IN = 0.0;
    // Sensor + loop + servo delay to predict ahead (seconds). Used by the moving overload.
    private static final double LATENCY_SEC = 0.0;
    // How far past the far stop the target must be before swinging all the way around.
    private static final double SWITCH_MARGIN_DEG = 10.0;
    // ========================================

    private static final double CENTER_DEG = 0.0;
    private static final double MAX_OFFSET_DEG = 175.0;

    private final ServoImplEx servo1;
    private final ServoImplEx servo2;

    private double currentTargetAngleDeg = CENTER_DEG;
    private double lastOffsetDeg = 0.0;
    private double lastServoPos = -1.0;
    private boolean targetReachable = true;

    public turret(Servo servo1, Servo servo2) {
        this.servo1 = (ServoImplEx) servo1;
        this.servo2 = (ServoImplEx) servo2;

        PwmControl.PwmRange pwmRange = new PwmControl.PwmRange(500, 2500);
        this.servo1.setPwmRange(pwmRange);
        this.servo2.setPwmRange(pwmRange);
    }

    public void init() {
    }

    public void setAngle(double targetAngleDeg) {
        if (Double.isNaN(targetAngleDeg) || Double.isInfinite(targetAngleDeg)) {
            targetReachable = false;
            return;
        }
        currentTargetAngleDeg = targetAngleDeg;

        double offset = wrapDegrees(targetAngleDeg - CENTER_DEG);
        double limit = Math.min(MAX_OFFSET_DEG, SERVO_SPAN_DEG * Math.min(CENTER_POS, 1.0 - CENTER_POS));

        // True if following the target means swinging the long way, from one stop to the other
        boolean swingAcross = offset * lastOffsetDeg < 0
                && Math.abs(offset) > 90 && Math.abs(lastOffsetDeg) > 90;
        double allowed = swingAcross ? limit - SWITCH_MARGIN_DEG : limit;

        targetReachable = Math.abs(offset) <= allowed;
        if (!targetReachable) {
            // Hold the stop we are already near
            offset = Math.copySign(limit, lastOffsetDeg);
        }
        lastOffsetDeg = offset;

        double pos = CENTER_POS - offset / SERVO_SPAN_DEG;
        pos = Math.max(0.0, Math.min(1.0, pos));

        if (Math.abs(pos - lastServoPos) > 0.0005) {
            servo1.setPosition(pos);
            servo2.setPosition(pos);
            lastServoPos = pos;
        }
    }

    /** Stationary aim. trimDeg is added to the aim; positive = CCW. */
    public double loop(Pose2D robotPose, Pose2D goalPose, double trimDeg) {
        return loop(robotPose, goalPose, trimDeg, 0, 0, 0, 0);
    }

    /**
     * Aim while moving.
     * vx, vy: FIELD-frame velocity in in/s. omega: deg/s, CCW positive.
     * flightTimeSec: time from the ball leaving the shooter to reaching the goal.
     */
    public double loop(Pose2D robotPose, Pose2D goalPose, double trimDeg,
                       double vx, double vy, double omega, double flightTimeSec) {
        // Predict where the robot will be when the command takes effect
        double x = robotPose.getX(DistanceUnit.INCH) + vx * LATENCY_SEC;
        double y = robotPose.getY(DistanceUnit.INCH) + vy * LATENCY_SEC;
        double headingDeg = robotPose.getHeading(AngleUnit.DEGREES) + omega * LATENCY_SEC;

        // Aim from the turret pivot, not the odometry point
        double h = Math.toRadians(headingDeg);
        double pivotX = x + PIVOT_FORWARD_IN * Math.cos(h) - PIVOT_LEFT_IN * Math.sin(h);
        double pivotY = y + PIVOT_FORWARD_IN * Math.sin(h) + PIVOT_LEFT_IN * Math.cos(h);

        // The ball inherits robot velocity, so aim at a goal shifted the opposite way
        double dX = goalPose.getX(DistanceUnit.INCH) - vx * flightTimeSec - pivotX;
        double dY = goalPose.getY(DistanceUnit.INCH) - vy * flightTimeSec - pivotY;

        double bearing = Math.toDegrees(Math.atan2(dY, dX)) - headingDeg;
        setAngle(bearing + trimDeg);
        return lastServoPos;
    }

    /** dX, dY must already be ROBOT-relative (+x forward, +y left), e.g. from a camera. */
    public double setAngleDYDX(double dY, double dX) {
        setAngle(Math.toDegrees(Math.atan2(dY, dX)));
        return lastServoPos;
    }

    public void end() {
    }

    public double getCurrentTargetAngle() {
        return currentTargetAngleDeg;
    }

    /** False when the last target was in the blind spot or invalid. Don't fire then. */
    public boolean isTargetReachable() {
        return targetReachable;
    }
    public double getServoPos(){
        return servo1.getPosition();
    }

    private double wrapDegrees(double angle) {
        angle %= 360.0;
        if (angle > 180.0) angle -= 360.0;
        if (angle < -180.0) angle += 360.0;
        return angle;
    }
}