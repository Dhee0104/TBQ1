package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

@Config
public class intake {
    private final DcMotorEx motor;

    public static double intakePower = .7;
    public static double outtakePower = -.8;

    public intake(DcMotorEx motor) {
        this.motor = motor;
        this.motor.setDirection(DcMotor.Direction.FORWARD);
    }

    /**
     * Call this in the OpMode's init() method.
     */
    public void init() {
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setPower(0.0);
    }

    /**
     * Call this repeatedly in the OpMode's loop() method.
     *
     * @param isIntaking  True when the button to pull items in is pressed
     * @param isReversing True when the button to push items out is pressed
     */
    public double loop(boolean isIntaking, boolean isReversing) {
        if (isIntaking) {
            motor.setPower(intakePower);
        } else if (isReversing) {
            motor.setPower(outtakePower);
        } else {
            motor.setPower(0.0);
        }
        return motor.getCurrent(CurrentUnit.AMPS);
    }

    /**
     * Call this in the OpMode's stop() or end() method.
     */
    public void end() {
        motor.setPower(0.0);
    }

    /**
     * Optional: Adjust default speeds dynamically.
     */
    public void setSpeeds(double intake, double outtake) {
        this.intakePower = intake;
        this.outtakePower = outtake;
    }
}
