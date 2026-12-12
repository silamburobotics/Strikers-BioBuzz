package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * Intake lift for the autos: moves BOTH lift servos together, like the teleop.
 *
 * The RIGHT servo is set up in each auto (reversed, same as teleop). This class adds the LEFT servo (normal direction, same as
 * teleop) and sets both to the same position, so the two arms move together.
 *
 * Usage in an auto:
 *   AutoLift.setupLeft(hardwareMap);                       // once at init: gets the left servo and puts it UP
 *   AutoLift.set(intakeLiftRight, StrikersConfig.INTAKE_LIFT_DOWN_POS);   // every lift step
 * If the left servo is not in the robot configuration, only the right servo moves (same as before).
 */
public class AutoLift {

    private static Servo left = null;

    /** Call once at init, before the first lift step. Gets the left servo and puts it UP. Safe if the servo is missing. */
    public static void setupLeft(HardwareMap hardwareMap) {
        try {
            left = hardwareMap.get(Servo.class, StrikersConfig.INTAKE_LIFT_LEFT_NAME);
        } catch (Exception e) {
            left = null; // no left servo in the configuration
        }
        if (left != null) {
            left.setPosition(StrikersConfig.INTAKE_LIFT_UP_POS);
        }
    }

    /** Moves the right servo (if present) and the left servo (if present) to the same position. */
    public static void set(Servo right, double position) {
        if (right != null) right.setPosition(position);
        if (left != null) left.setPosition(position);
    }
}
