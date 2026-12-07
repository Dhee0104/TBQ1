package org.firstinspires.ftc.teamcode.teleops;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(name = "Single Motor Test", group = "Diagnostics")
public class motorTest extends OpMode {

    private DcMotorEx testMotor;

    // Change this string to match the exact hardware map name configured on your Robot Controller
    private static final String MOTOR_CONFIG_NAME = "testMotor";

    @Override
    public void init() {
        try {
            testMotor = hardwareMap.get(DcMotorEx.class, MOTOR_CONFIG_NAME);
            testMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            testMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

            telemetry.addData("Status", "Motor initialized successfully!");
        } catch (Exception e) {
            telemetry.addData("Status", "ERROR: Motor '" + MOTOR_CONFIG_NAME + "' not found in config!");
        }
        telemetry.update();
    }

    @Override
    public void loop() {
        if (testMotor != null) {
            // Use left stick Y to control motor power (-1.0 to 1.0)
            if(gamepad1.a) {
                testMotor.setPower(.5);
            }else{
                testMotor.setPower(0);
            }
            // Toggle encoder mode using the A button if needed

        } else {
            telemetry.addLine("Check your configuration name in code!");
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        if (testMotor != null) {
            testMotor.setPower(0.0);
        }
    }
}