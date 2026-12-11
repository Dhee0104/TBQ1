package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.Servo;

public class flowermech {
    private final Servo servo1;
    private final Servo servo2;

    // Adjustable position constants (tune these based on your physical mechanical stops)
    private static final double UP_POSITION = 0.3;
    private static final double DOWN_POSITION = 0.73;

    public flowermech(Servo servo1, Servo servo2) {
        this.servo1 = servo1;//ch
        this.servo2 = servo2;
    }

    public void init() {
        // Default to the up position on startup
        setPosition(false);
    }

    /**
     * Commands the mechanism to the up or down position.
     * @param isDown true for up position, false for down position
     */
    public void setPosition(boolean isDown) {
        double targetPos = isDown ? DOWN_POSITION : UP_POSITION;

        servo1.setPosition(targetPos);
        servo2.setPosition(1.0 - targetPos); // Mirrored for opposite mounting
    }

    /**
     * Periodic loop method called from TeleOp.
     */
    public void loop(boolean isDown) {
        setPosition(isDown);
    }

    public void end() {
        setPosition(false); // Safe default when match ends
    }
}