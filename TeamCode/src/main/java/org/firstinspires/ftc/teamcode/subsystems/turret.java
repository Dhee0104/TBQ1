package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImpl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

public class turret {
    private final ServoImplEx servo1;
    private final ServoImplEx servo2;

    public double targetAngleDeg = 180.0;
    public double angleOffsetDeg = 0.0;
    private double lastServoPos = -1.0;

    // Configurable rotation limits (adjust as needed for your mechanical stops)
    public static double maxAngleRightDeg = 160.0;
    public static double angleLimitRightDeg = 159.0;
    public static double maxAngleLeftDeg = -160.0;
    public static double angleLimitLeftDeg = -159.0;

    public turret(Servo tur1, Servo tur2) {
        servo1 = (ServoImplEx) tur1;
        servo2 = (ServoImplEx) tur2;

        // Configure 500µs - 2500µs PWM range for Axon servos
        PwmControl.PwmRange pwmRange = new PwmControl.PwmRange(500, 2500);
        servo1.setPwmRange(pwmRange);
        servo2.setPwmRange(pwmRange);

        servo1.setDirection(Servo.Direction.FORWARD);
        servo2.setDirection(Servo.Direction.FORWARD);

        // Start both servos centered at 0.5
        servo1.setPosition(0.5);
        servo2.setPosition(0.5);
        lastServoPos = 0.5;
    }

    public void init() {
        setTarget(180.0);
        angleOffsetDeg = 0.0;
    }

    /**
     * Calculates and sets the target angle automatically based on robot and goal poses.
     */
    public void setTargetToGoal(Pose2D robotPose, Pose2D goalPose) {
        double dX = goalPose.getX(DistanceUnit.INCH) - robotPose.getX(DistanceUnit.INCH);
        double dY = goalPose.getY(DistanceUnit.INCH) - robotPose.getY(DistanceUnit.INCH);

        double fieldAngleDeg = Math.toDegrees(Math.atan2(dY, dX));
        double robotHeadingDeg = Math.toDegrees(robotPose.getHeading(AngleUnit.RADIANS));

        double desiredAngle = angleWrapDeg(robotHeadingDeg - fieldAngleDeg);
        setTarget(desiredAngle);
    }

    public double calculateTargetAngle(double dX, double dY, double robotHeadingRad) {
        // 1. Calculate the absolute field-relative angle to the target
        double fieldAngleRad = Math.atan2(dY, dX);

        // 2. Subtract robot heading to convert field angle to chassis-relative angle
        double relativeRad = fieldAngleRad - robotHeadingRad;

        // 3. Convert to degrees and clean up using angleWrapDeg
        return angleWrapDeg(Math.toDegrees(relativeRad));
    }

    public void setTarget(double target) {
        target = angleWrapDeg(target);
        targetAngleDeg = target;
    }

    public void turretRight() {
        angleOffsetDeg += 2.5;
    }

    public void turretLeft() {
        angleOffsetDeg -= 2.5;
    }

    public void turretOffsetReset() {
        angleOffsetDeg = 0.0;
    }

    /**
     * Converts target angle + offset into servo position [0.0, 1.0] and writes if changed.
     */
    public void update() {
        double finalAngle = targetAngleDeg + angleOffsetDeg;
        double servoPos = targetAngleToServoPosition(finalAngle);
        writeServoPosition(servoPos);
    }

    private void writeServoPosition(double pos) {
        // Delta-caching prevents flooding the USB bus every loop cycle
        if (Math.abs(pos - lastServoPos) > 0.0005) {
            servo1.setPosition(pos);
            servo2.setPosition(pos);
            lastServoPos = pos;
        }
    }

    public static double targetAngleToServoPosition(double targetAngleDeg) {
        double relativeAngle = targetAngleDeg - 180.0;
        relativeAngle = angleWrapDeg(relativeAngle);
        relativeAngle = Math.max(angleLimitLeftDeg, Math.min(angleLimitRightDeg, relativeAngle));

        double pos = 0.5 - (relativeAngle / (2.0 * maxAngleRightDeg));
        return Math.max(0.0, Math.min(1.0, pos));
    }

    public static double angleWrapDeg(double angle) {
        while (angle > 180.0) angle -= 360.0;
        while (angle < -180.0) angle += 360.0;
        if (angle == -180.0) return 180.0;
        return angle;
    }

    public double loop(Pose2D robotPose, Pose2D goalPose) {
        setTargetToGoal(robotPose, goalPose);
        update();
        return lastServoPos;
    }

    public void end() {
        setTarget(180.0);
        update();
    }

    public double getCurrentTargetAngle() {
        return targetAngleDeg + angleOffsetDeg;
    }
}