package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

/** Raises and lowers the intake. Calling up() or down() also powers the servo. */
public class Lift {

    private static final double UP_POSITION = 0.65;
    private static final double DOWN_POSITION = 0.2;

    public final ServoImplEx lift;
    private boolean up;

    public Lift(HardwareMap hardwareMap) {
        lift = hardwareMap.get(ServoImplEx.class, "lift");
    }

    public void up() {
        lift.setPosition(UP_POSITION);
        up = true;
    }

    public void down() {
        lift.setPosition(DOWN_POSITION);
        up = false;
    }

    /** True if the last command was up(). */
    public boolean isUp() {
        return up;
    }
}