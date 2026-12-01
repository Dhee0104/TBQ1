package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

public class turret {
    private final Servo servo1;
    private final Servo servo2;

    private double currentTargetAngleDeg = 180.0;

    // Axon 355-degree servo limits
    private static final double MAX_SERVO_RANGE_DEG = 360;
    private static final double MIN_ANGLE_DEG = 0;
    private static final double MAX_ANGLE_DEG = 360;
    private static final double CENTER_ANGLE_DEG = 180.0; // Facing -X (0.5 servo pos)

    // Prevents 355° whip-around jitter when aiming near 0° (+X)
    private static final double HYSTERESIS_BUFFER_DEG = 5;

    public turret(Servo servo1, Servo servo2) {
        this.servo1 = servo1;
        this.servo2 = servo2;
    }

    public void init() {
        setAngle(CENTER_ANGLE_DEG); // Points toward -X (180°)
    }

    public double calculateTargetAngle(double dX, double dY, double robotHeadingRad) {
        double fieldAngleRad = Math.atan2(dY, dX);
        double relativeDeg = AngleUnit.normalizeDegrees(
                Math.toDegrees(fieldAngleRad - robotHeadingRad)
        );
        return (relativeDeg + 360.0) % 360.0;
    }

    /**
     * Commands the turret to a robot-relative angle [0, 360) with front-deadzone hysteresis.
     */
    public void setAngle(double angleDeg) {
        // 1. Wrap incoming angle into [0, 360)
        double wrappedAngle = ((angleDeg % 360.0) + 360.0) % 360.0;

        // 2. Hysteresis check near the 0° (+X) blind spot
        // Check if target is within ±HYSTERESIS_BUFFER_DEG of 0° (e.g., 350° to 360° or 0° to 10°)
        boolean isNearFrontDeadzone = (wrappedAngle < HYSTERESIS_BUFFER_DEG) ||
                (wrappedAngle > (360.0 - HYSTERESIS_BUFFER_DEG));

        double clampedAngle;
        if (isNearFrontDeadzone) {
            // Stay pinned to whichever side the turret is currently on
            if (this.currentTargetAngleDeg < CENTER_ANGLE_DEG) {
                clampedAngle = MIN_ANGLE_DEG; // Hold left limit (2.5°)
            } else {
                clampedAngle = MAX_ANGLE_DEG; // Hold right limit (357.5°)
            }
        } else {
            // Normal operation outside the front buffer
            clampedAngle = Math.max(MIN_ANGLE_DEG, Math.min(MAX_ANGLE_DEG, wrappedAngle));
        }

        this.currentTargetAngleDeg = clampedAngle;

        // 3. Map to servo position [0.0, 1.0] where 180° = 0.5
        double offsetFromCenter = clampedAngle - CENTER_ANGLE_DEG;
        double servoPosition = 0.5 - (offsetFromCenter / MAX_SERVO_RANGE_DEG);

        servoPosition = Math.max(0.0, Math.min(1.0, servoPosition));

        servo1.setPosition(servoPosition);
        servo2.setPosition(servoPosition);
    }

    public double loop(Pose2D robotPose, Pose2D goalPose) {
        double dX = goalPose.getX(DistanceUnit.INCH) - robotPose.getX(DistanceUnit.INCH);
        double dY = goalPose.getY(DistanceUnit.INCH) - robotPose.getY(DistanceUnit.INCH);
        double robotHeadingRad = robotPose.getHeading(AngleUnit.RADIANS);

        double targetAngle = calculateTargetAngle(dX, dY, robotHeadingRad);
        setAngle(targetAngle);
        return servo1.getPosition();
    }
    public void end() {
        setAngle(CENTER_ANGLE_DEG);
    }

    public double getCurrentTargetAngle() {
        return currentTargetAngleDeg;
    }
}
