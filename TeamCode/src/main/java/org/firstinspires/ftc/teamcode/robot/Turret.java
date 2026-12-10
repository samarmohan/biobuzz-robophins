package org.firstinspires.ftc.teamcode.robot;

import static org.firstinspires.ftc.teamcode.utils.TeleOpConstants.*;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.utils.PID;

/**
 * Turret rotation. Aiming is a PID that drives the Limelight tx to zero; manual rotation is a stick.
 *
 * autoAim() and manualRotate() are requests that only last one loop: call them every loop while
 * the button is held and the turret stops the moment you stop calling them. Manual wins over auto.
 * Call update() every loop to send the power to the motor.
 */
public class Turret {

    private final DcMotorEx spin;
    private final PID aimPID = new PID(AIM_KP, AIM_KI, AIM_KD, AIM_KF, 0.0);

    private double aimPower = 0;      // requested this loop
    private double manualPower = 0;   // requested this loop
    private double spinPower = 0;     // what was sent to the motor last update()

    private double filteredTx = 0;
    private boolean hasFilteredTx = false;
    private boolean inDeadzone = false;

    public Turret(HardwareMap hardwareMap) {
        spin = hardwareMap.get(DcMotorEx.class, "turretSpin");

        spin.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        spin.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        spin.setDirection(DcMotorSimple.Direction.FORWARD);
        spin.setPower(0);
    }

    // ---------------------------------------------------------------------------------------
    // Manual rotation
    // ---------------------------------------------------------------------------------------

    /** stick is -1 to 1 (a joystick axis). Full stick = MANUAL_ROTATION_MAX_POWER. */
    public void manualRotate(double stick) {
        if (!Double.isFinite(stick)) {
            stick = 0;
        }
        manualPower = Range.clip(stick, -1.0, 1.0) * MANUAL_ROTATION_MAX_POWER;
    }

    // ---------------------------------------------------------------------------------------
    // Auto aim
    // ---------------------------------------------------------------------------------------

    /** Turns the turret so tx goes to zero. If there is no target it holds still. */
    public void autoAim(boolean hasTarget, double tx) {
        if (!hasTarget || !Double.isFinite(tx)) {
            holdSpin();
            return;
        }

        smoothTx(tx);
        updateDeadzone();

        if (inDeadzone) {
            aimPower = 0;
            aimPID.reset();
            return;
        }

        // PID error = 0 - tx, so negate to get "positive tx = positive power"
        double output = -aimPID.update(0.0, filteredTx / AIM_TX_SCALE_DEGREES);
        aimPower = Range.clip(AIM_SIGN * output, -AIM_AUTO_MAX_POWER, AIM_AUTO_MAX_POWER);
    }

    /** Stops aiming and clears the filter and PID. Call when auto aim ends. */
    public void holdSpin() {
        aimPower = 0;

        filteredTx = 0;
        hasFilteredTx = false;
        inDeadzone = false;

        aimPID.reset();
    }

    /** Low-pass filter so a noisy tx doesn't jerk the turret. */
    private void smoothTx(double tx) {
        if (!hasFilteredTx) {
            filteredTx = tx;
            hasFilteredTx = true;
        } else {
            filteredTx += AIM_TX_FILTER_ALPHA * (tx - filteredTx);
        }
    }

    /** Stop turning inside AIM_DEADZONE; only start again once tx grows past AIM_DEADZONE_EXIT. */
    private void updateDeadzone() {
        double size = Math.abs(filteredTx);

        if (inDeadzone) {
            if (size >= AIM_DEADZONE_EXIT) {
                inDeadzone = false;
            }
        } else if (size <= AIM_DEADZONE) {
            inDeadzone = true;
        }
    }

    // ---------------------------------------------------------------------------------------
    // Stop / update
    // ---------------------------------------------------------------------------------------

    /** Immediately stops the turret and clears everything. */
    public void stopRotation() {
        manualPower = 0;
        holdSpin();

        spinPower = 0;
        spin.setPower(0);
    }

    public void update() {
        spinPower = Math.abs(manualPower) > 0.001 ? manualPower : aimPower;
        spin.setPower(spinPower);

        // Requests only last one loop
        aimPower = 0;
        manualPower = 0;
    }

    // ---------------------------------------------------------------------------------------
    // Getters (telemetry)
    // ---------------------------------------------------------------------------------------

    public double getSpinPower() {
        return spinPower;
    }

    public double getFilteredAimTx() {
        return filteredTx;
    }

    public boolean isAimInDeadzone() {
        return inDeadzone;
    }
}