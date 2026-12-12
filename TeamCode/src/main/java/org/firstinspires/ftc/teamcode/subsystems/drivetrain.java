package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

public class drivetrain {
    private final DcMotorEx leftFront, rightFront, leftBack, rightBack;
    private final GoBildaPinpointDriver pinpoint;

    // Caching fields to eliminate object allocations (GC pressure) and redundant queries
    private Pose2D cachedPose = new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.RADIANS, 0);
    private double cachedHeadingRad = 0.0;

    // Motor power caching to prevent flooding the USB bus every loop
    private double lastLF = -999.0;
    private double lastLB = -999.0;
    private double lastRF = -999.0;
    private double lastRB = -999.0;

    public drivetrain(HardwareMap hardwareMap) {
        // 1. Initialize Motors
        leftFront = hardwareMap.get(DcMotorEx.class, "fl");
        rightFront = hardwareMap.get(DcMotorEx.class, "fr");
        leftBack = hardwareMap.get(DcMotorEx.class, "bl");
        rightBack = hardwareMap.get(DcMotorEx.class, "br");

        leftFront.setDirection(DcMotor.Direction.REVERSE);
        leftBack.setDirection(DcMotor.Direction.REVERSE);
        rightFront.setDirection(DcMotor.Direction.FORWARD);
        rightBack.setDirection(DcMotor.Direction.FORWARD);

        // 2. Initialize Pinpoint Odometry Computer
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pin");
    }

    public void init(Pose2D initPose) {
        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.REVERSED);
        pinpoint.setOffsets(-76.74502, -99.24, DistanceUnit.MM); // constants are perfect


        pinpoint.recalibrateIMU();
        pinpoint.setPosition(initPose);

        // Prime the cache immediately upon init
        pinpoint.update();
        cachedPose = pinpoint.getPosition();
        cachedHeadingRad = cachedPose.getHeading(AngleUnit.RADIANS);
    }

    public void setPose(Pose2D pose){
        pinpoint.setPosition(pose);
    }

    public void loop(double drive, double strafe, double turn, boolean fieldCentric) {
        // 1. Update odometry sensor ONCE per loop cycle and cache the result
        pinpoint.update();
        cachedPose = pinpoint.getPosition();
        cachedHeadingRad = cachedPose.getHeading(AngleUnit.RADIANS);

        double rotX = strafe;
        double rotY = drive;

        if (fieldCentric) {
            double cos = Math.cos(-cachedHeadingRad);
            double sin = Math.sin(-cachedHeadingRad);
            rotX = strafe * cos - drive * sin;
            rotY = strafe * sin + drive * cos;
        }

        // Mecanum kinematics mixing
        double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(turn), 1.0);
        double frontLeftPower  = (rotY + rotX + turn) / denominator;
        double backLeftPower   = (rotY - rotX + turn) / denominator;
        double frontRightPower = (rotY - rotX - turn) / denominator;
        double backRightPower  = (rotY + rotX - turn) / denominator;

        // 2. Set motor powers only when values change to minimize USB traffic
        setMotorPowers(frontLeftPower, backLeftPower, frontRightPower, backRightPower);
    }

    private void setMotorPowers(double lf, double lb, double rf, double rb) {
        if (Math.abs(lf - lastLF) > 0.001) { leftFront.setPower(lf); lastLF = lf; }
        if (Math.abs(lb - lastLB) > 0.001) { leftBack.setPower(lb); lastLB = lb; }
        if (Math.abs(rf - lastRF) > 0.001) { rightFront.setPower(rf); lastRF = rf; }
        if (Math.abs(rb - lastRB) > 0.001) { rightBack.setPower(rb); lastRB = rb; }
    }

    public void end() {
        leftFront.setPower(0);
        rightFront.setPower(0);
        leftBack.setPower(0);
        rightBack.setPower(0);
        lastLF = lastLB = lastRF = lastRB = -999.0;
    }

    // --- Optimized Getters returning cached data without instantiating new objects ---

    public Pose2D getPose() {
        return cachedPose;
    }

    public double getX(DistanceUnit unit) {
        return cachedPose.getX(unit);
    }

    public double getY(DistanceUnit unit) {
        return cachedPose.getY(unit);
    }

    public double getHeading(AngleUnit unit) {
        return cachedPose.getHeading(unit);
    }

    public double getVelocityX(DistanceUnit unit) {
        return pinpoint.getVelX(unit);
    }

    public double getVelocityY(DistanceUnit unit) {
        return pinpoint.getVelY(unit);
    }
}