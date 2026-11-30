
package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Kickup {

    private final DcMotor kickup;

    private static final double PRELOAD_POWER = -0.35;
    private static final double SHOOT_POWER = 1.0;

    public Kickup(HardwareMap hardwareMap) {

        kickup = hardwareMap.get(
                DcMotor.class,
                "kickup"
        );

        kickup.setDirection(DcMotorSimple.Direction.REVERSE);
        kickup.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        kickup.setPower(0);
    }

    // Reverse preload.
    public void push() {
        kickup.setPower(PRELOAD_POWER);
    }

    // Full-power shooting.
    public void shoot() {
        kickup.setPower(SHOOT_POWER);
    }

    // Completely stop the motor.
    public void stop() {
        kickup.setPower(0);
    }

    public double getPreloadPower() {
        return PRELOAD_POWER;
    }

    public double getShootPower() {
        return SHOOT_POWER;
    }
}
