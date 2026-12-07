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

    // 0.5 servo position = 180° (pointing straight backward), max range = 350° (5° to 355°)
    private static final double CENTER_DEG = 180.0;
    private static final double TOTAL_RANGE_DEG = 350.0;
    private static final double HALF_RANGE_DEG = TOTAL_RANGE_DEG / 2.0; // 175°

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
        this.currentTargetAngleDeg = targetAngleDeg;

        // 1. Offset from 180° center, wrapped to [-180, 180]
        double relative = wrapDegrees(targetAngleDeg - CENTER_DEG);

        // 2. Clamp to ±175° (350° total range: 5° to 355°)
        relative = Math.max(-HALF_RANGE_DEG, Math.min(HALF_RANGE_DEG, relative));

        // 3. Map [-175°, +175°] directly to [0.0, 1.0] with 180° at 0.5
        double servoPosition = 0.5 - (relative / TOTAL_RANGE_DEG);
        servoPosition = Math.max(0.0, Math.min(1.0, servoPosition));

        // 4. Write only when position changes beyond deadband
        if (Math.abs(servoPosition - lastServoPos) > 0.0005) {
            servo1.setPosition(servoPosition);
            servo2.setPosition(servoPosition);
            lastServoPos = servoPosition;
        }
    }

    public double loop(Pose2D robotPose, Pose2D goalPose) {
        double dX = goalPose.getX(DistanceUnit.INCH) - robotPose.getX(DistanceUnit.INCH);
        double dY = goalPose.getY(DistanceUnit.INCH) - robotPose.getY(DistanceUnit.INCH);

        double fieldAngle = Math.toDegrees(Math.atan2(dY, dX));
        double heading = robotPose.getHeading(AngleUnit.DEGREES);

        // Offset by 180° because 0.5 (180°) physically points backward on the robot
        double relative = wrapDegrees(fieldAngle - heading + 180.0);
        setAngle(CENTER_DEG + relative);

        return lastServoPos;
    }

    public void end() {
    }

    public double getCurrentTargetAngle() {
        return currentTargetAngleDeg;
    }

    private double wrapDegrees(double angle) {
        while (angle > 180.0) angle -= 360.0;
        while (angle < -180.0) angle += 360.0;
        return angle;
    }
}
