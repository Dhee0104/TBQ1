package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

public class turret {
    private final ServoImplEx servo1;
    private final ServoImplEx servo2;

    private double currentTargetAngleDeg = 180.0;
    private double lastServoPos = -1.0;

    private static final double MAX_SERVO_RANGE_DEG = 360.0;
    private static final double CENTER_ANGLE_DEG = 180.0;

    public turret(Servo servo1, Servo servo2) {
        // Cast standard Servos to ServoImplEx to unlock advanced PWM control
        this.servo1 = (ServoImplEx) servo1;
        this.servo2 = (ServoImplEx) servo2;

        // Configure 500µs to 2500µs pulse width range for extended-range servos (like Axons)
        PwmControl.PwmRange pwmRange = new PwmControl.PwmRange(500, 2500);
        this.servo1.setPwmRange(pwmRange);
        this.servo2.setPwmRange(pwmRange);

        // Ensure PWM output is enabled
        this.servo1.setPwmEnable();
        this.servo2.setPwmEnable();
    }

    public void init() {
        setAngle(CENTER_ANGLE_DEG); // Points toward 180° (0.5)
    }

    public double calculateTargetAngle(double dX, double dY, double robotHeadingRad) {
        double fieldAngleRad = Math.atan2(dY, dX);
        double relativeDeg = AngleUnit.normalizeDegrees(
                Math.toDegrees(fieldAngleRad - robotHeadingRad)
        );
        return (relativeDeg + 360.0) % 360.0;
    }

    public void setAngle(double angleDeg) {
        // 1. Wrap incoming angle into [0, 360)
        double wrappedAngle = ((angleDeg % 360.0) + 360.0) % 360.0;
        this.currentTargetAngleDeg = wrappedAngle;

        // 2. Map to servo position [0.0, 1.0] where 180° = 0.5, 0° = 1.0, 360° = 0.0
        double servoPosition = 0.5 - ((wrappedAngle - CENTER_ANGLE_DEG) / MAX_SERVO_RANGE_DEG);

        // 3. Clamp between 0.05 and 1.0 to prevent hardware glitching at the absolute ends
        servoPosition = Math.max(0.00, Math.min(1.0, servoPosition));

        writeServoPosition(servoPosition);
    }

    private void writeServoPosition(double pos) {
        if (Math.abs(pos - lastServoPos) > 0.0005) {
            servo1.setPosition(pos);
            servo2.setPosition(pos);
            lastServoPos = pos;
        }
    }

    public double loop(Pose2D robotPose, Pose2D goalPose) {
        double dX = goalPose.getX(DistanceUnit.INCH) - robotPose.getX(DistanceUnit.INCH);
        double dY = goalPose.getY(DistanceUnit.INCH) - robotPose.getY(DistanceUnit.INCH);
        double robotHeadingRad = robotPose.getHeading(AngleUnit.RADIANS);

        double targetAngle = calculateTargetAngle(dX, dY, robotHeadingRad);
        setAngle(targetAngle);
        return lastServoPos;
    }

    public void end() {
        setAngle(CENTER_ANGLE_DEG);
    }

    public double getCurrentTargetAngle() {
        return currentTargetAngleDeg;
    }
}