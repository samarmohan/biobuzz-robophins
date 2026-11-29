
package org.firstinspires.ftc.teamcode.robot;

import static org.firstinspires.ftc.teamcode.utils.TeleOpConstants.*;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.utils.PID;

public class Turret {

    // Motors
    private final DcMotorEx flywheel;
    private final DcMotorEx turretSpin;

    // PID controllers
    private final PID flywheelPID;
    private final PID aimPID;

    // Flywheel data
    private double targetRPM = 0;
    private double currentRPM = 0;
    private double flywheelPower = 0;
    private double rawEncoderVelocity = 0;

    // Encoder monitoring
    private int lastEncoderPosition = 0;
    private double lastEncoderMotionTime = 0;
    private double lastUpdateTime = 0;

    private boolean flywheelWasRequested = false;
    private boolean flywheelEncoderFault = false;
    private String flywheelFaultMessage = "";

    // Turret rotation
    private static final double AIM_MAX_POWER = 1.0;
    private static final double AIM_SIGN = 1.0;
    private static final double AIM_MULTIPLIER = 1.0;

    private double aimPower = 0;
    private double manualPower = 0;
    private double spinPower = 0;

    // -------------------------
    // Constructor
    // -------------------------

    public Turret(HardwareMap hardwareMap) {

        // Flywheel
        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");

        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheel.setDirection(DcMotorSimple.Direction.FORWARD);
        flywheel.setPower(0);

        // Turret rotation
        turretSpin = hardwareMap.get(DcMotorEx.class, "turretSpin");

        turretSpin.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turretSpin.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turretSpin.setDirection(DcMotorSimple.Direction.FORWARD);

        // Custom flywheel PID
        flywheelPID = new PID(
                POLLEN_FLYWHEEL_KP,
                POLLEN_FLYWHEEL_KI,
                POLLEN_FLYWHEEL_KD,
                0.0,
                POLLEN_FLYWHEEL_DEADZONE
        );

        // Custom aiming PID
        aimPID = new PID(
                AIM_KP,
                AIM_KI,
                AIM_KD,
                AIM_KF,
                AIM_DEADZONE
        );

        lastEncoderPosition = flywheel.getCurrentPosition();

        double now = System.nanoTime() / 1e9;
        lastEncoderMotionTime = now;
        lastUpdateTime = now;
    }

    // -------------------------
    // Flywheel controls
    // -------------------------

    public void setTargetRPM(double rpm) {

        if (!Double.isFinite(rpm)) {
            return;
        }

        targetRPM = Range.clip(rpm, 0, MAX_FLYWHEEL_RPM);
    }

    public void adjustTargetRPM(double delta) {
        setTargetRPM(targetRPM + delta);
    }

    public double getTargetRPM() {
        return targetRPM;
    }

    public double getRPM() {
        return currentRPM;
    }

    public double getPower() {
        return flywheelPower;
    }

    public double getRawEncoderVelocity() {
        return rawEncoderVelocity;
    }

    public int getEncoderPosition() {
        return flywheel.getCurrentPosition();
    }

    public boolean hasFlywheelEncoderFault() {
        return flywheelEncoderFault;
    }

    public String getFlywheelFaultMessage() {
        return flywheelFaultMessage;
    }

    public void clearFlywheelFault() {

        if (targetRPM > 0) {
            return;
        }

        flywheelEncoderFault = false;
        flywheelFaultMessage = "";

        lastEncoderPosition = flywheel.getCurrentPosition();

        double now = System.nanoTime() / 1e9;
        lastEncoderMotionTime = now;

        flywheelWasRequested = false;
    }

    public void stopFlywheel() {

        targetRPM = 0;
        flywheelPower = 0;

        flywheel.setPower(0);
        flywheelPID.reset();

        flywheelWasRequested = false;
    }

    // -------------------------
    // Flywheel update
    // -------------------------

    private void updateFlywheel(double now, double dt) {

        int encoderPosition = flywheel.getCurrentPosition();

        // Keep the SIGNED value for diagnostics.
        rawEncoderVelocity = flywheel.getVelocity();

        // This flywheel only operates in one intended direction.
        // Absolute value prevents reversed encoder polarity
        // from producing runaway positive feedback.
        currentRPM = Math.abs(rawEncoderVelocity)
                * 60.0 / FLYWHEEL_TICKS_PER_REV;

        // Stop requested.
        if (targetRPM <= 0) {

            flywheelPower = 0;
            flywheel.setPower(0);

            flywheelPID.reset();

            flywheelWasRequested = false;
            lastEncoderPosition = encoderPosition;
            lastEncoderMotionTime = now;

            return;
        }

        // A latched fault always keeps the motor off.
        if (flywheelEncoderFault) {
            flywheelPower = 0;
            flywheel.setPower(0);
            return;
        }

        // Start monitoring when the flywheel is first requested.
        if (!flywheelWasRequested) {

            flywheelWasRequested = true;

            lastEncoderPosition = encoderPosition;
            lastEncoderMotionTime = now;

        } else if (encoderPosition != lastEncoderPosition) {

            lastEncoderPosition = encoderPosition;
            lastEncoderMotionTime = now;
        }

        // Encoder watchdog:
        // No encoder movement while running means we cannot
        // safely trust the velocity feedback.
        if (now - lastEncoderMotionTime
                > FLYWHEEL_ENCODER_NO_MOTION_TIMEOUT_SEC) {

            flywheelEncoderFault = true;

            flywheelFaultMessage =
                    "NO ENCODER MOVEMENT: check encoder cable, motor, "
                            + "mechanical stall, or insufficient startup power.";

            flywheelPower = 0;
            flywheel.setPower(0);

            flywheelPID.reset();

            return;
        }

        // Target-scaled feedforward.
        double feedForward =
                POLLEN_FLYWHEEL_KS
                        + POLLEN_FLYWHEEL_KV * targetRPM;
        // Custom PIDF.
        double output = flywheelPID.updateWithFeedForward(
                targetRPM,
                currentRPM,
                feedForward
        );

        // A one-direction flywheel should never receive
        // reverse power just to slow down.
        double desiredPower = Range.clip(
                output,
                0.0,
                FLYWHEEL_MAX_POWER
        );

        // Limit acceleration of commanded motor power.
        double maximumPowerChange =
                FLYWHEEL_POWER_RAMP_PER_SEC * dt;

        if (desiredPower > flywheelPower) {

            flywheelPower = Math.min(
                    desiredPower,
                    flywheelPower + maximumPowerChange
            );

        } else {

            // Reduce power immediately when overspeeding.
            flywheelPower = desiredPower;
        }

        flywheel.setPower(flywheelPower);
    }

    // -------------------------
    // Manual turret rotation
    // -------------------------

    public void manualRotate(double power) {

        if (!Double.isFinite(power)) {
            power = 0;
        }

        manualPower = Range.clip(
                power,
                -AIM_MAX_POWER,
                AIM_MAX_POWER
        );
    }

    public void stopRotation() {

        manualPower = 0;
        aimPower = 0;

        aimPID.reset();
    }

    // -------------------------
    // Autoaim
    // -------------------------

    public void autoAim(boolean hasTarget, double tx) {

        if (!hasTarget || !Double.isFinite(tx)) {
            holdSpin();
            return;
        }

        double output = -aimPID.update(0.0, tx);

        aimPower = AIM_SIGN * output * AIM_MULTIPLIER;
    }

    public void holdSpin() {

        aimPower = 0;
        aimPID.reset();
    }

    public double getSpinPower() {
        return spinPower;
    }

    // -------------------------
    // Main update
    // -------------------------

    public void update() {

        double now = System.nanoTime() / 1e9;

        double dt = now - lastUpdateTime;
        lastUpdateTime = now;

        if (!Double.isFinite(dt) || dt <= 0) {
            dt = 0.02;
        }

        dt = Range.clip(dt, 0.005, 0.1);

        // Flywheel PIDF
        updateFlywheel(now, dt);

        // Manual turret rotation has priority.
        if (Math.abs(manualPower) > 0.001) {

            spinPower = manualPower;

        } else {

            spinPower = Range.clip(
                    aimPower,
                    -AIM_MAX_POWER,
                    AIM_MAX_POWER
            );
        }

        turretSpin.setPower(spinPower);

        // Clear autoaim command after applying it.
        aimPower = 0;
    }
}
