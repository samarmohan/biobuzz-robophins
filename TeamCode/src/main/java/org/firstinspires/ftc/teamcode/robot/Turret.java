
package org.firstinspires.ftc.teamcode.robot;

import static org.firstinspires.ftc.teamcode.utils.TeleOpConstants.*;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.utils.PID;

public class Turret {

    private final DcMotorEx flywheel;
    private final DcMotorEx turretSpin;

    private final PID flywheelPID;
    private final PID aimPID;

    // =========================================================
    // FLYWHEEL CONFIGURATION
    // =========================================================

    private static final double FLYWHEEL_KS = 0.15;
    private static final double FLYWHEEL_KV = 0.00020;

    private static final double STARTUP_POWER = 0.40;
    private static final double STARTUP_MIN_TIME = 0.50;
    private static final double STARTUP_MIN_RPM = 200.0;
    private static final double STARTUP_TIMEOUT = 4.0;

    private static final double NO_MOTION_TIMEOUT = 2.0;
    private static final double HIGH_POWER_THRESHOLD = 0.28;

    // Flywheel state
    private double targetRPM = 0;
    private double currentRPM = 0;
    private double rawEncoderVelocity = 0;
    private double flywheelPower = 0;

    private int startupStartPosition = 0;
    private int lastEncoderPosition = 0;

    private double startupStartTime = 0;
    private double lastEncoderMotionTime = 0;

    private boolean startupActive = false;
    private boolean flywheelEncoderFault = false;
    private boolean lowPowerStopped = false;

    private String flywheelStatus = "STOPPED";
    private String flywheelFaultMessage = "";

    // =========================================================
    // TURRET ROTATION CONFIGURATION
    // =========================================================

    private static final double AIM_MAX_POWER = 1.0;
    private static final double AIM_SIGN = 1.0;
    private static final double AIM_MULTIPLIER = 1.0;

    // Filtered Limelight TX
    private double filteredTx = 0;
    private boolean hasFilteredTx = false;

    // Deadzone hysteresis
    private boolean aimInDeadzone = false;

    // Turret powers
    private double aimPower = 0;
    private double manualPower = 0;
    private double spinPower = 0;

    // =========================================================
    // CONSTRUCTOR
    // =========================================================

    public Turret(HardwareMap hardwareMap) {

        // -------------------------
        // Flywheel
        // -------------------------

        flywheel = hardwareMap.get(
                DcMotorEx.class,
                "flywheel"
        );

        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT
        );
        flywheel.setDirection(DcMotorSimple.Direction.FORWARD);
        flywheel.setPower(0);

        // -------------------------
        // Turret rotation
        // -------------------------

        turretSpin = hardwareMap.get(
                DcMotorEx.class,
                "turretSpin"
        );

        turretSpin.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turretSpin.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );
        turretSpin.setDirection(DcMotorSimple.Direction.FORWARD);
        turretSpin.setPower(0);

        // -------------------------
        // Flywheel custom PIDF
        // -------------------------

        flywheelPID = new PID(
                POLLEN_FLYWHEEL_KP,
                POLLEN_FLYWHEEL_KI,
                POLLEN_FLYWHEEL_KD,
                0.0,
                POLLEN_FLYWHEEL_DEADZONE
        );

        // -------------------------
        // Autoaim PID
        // -------------------------

        // Deadzone is handled separately in degrees.
        // The PID receives normalized TX values.
        aimPID = new PID(
                AIM_KP,
                AIM_KI,
                AIM_KD,
                AIM_KF,
                0.0
        );

        int position = flywheel.getCurrentPosition();

        startupStartPosition = position;
        lastEncoderPosition = position;

        double now = System.nanoTime() / 1e9;

        startupStartTime = now;
        lastEncoderMotionTime = now;
    }

    // =========================================================
    // FLYWHEEL CONTROLS
    // =========================================================

    public void setTargetRPM(double rpm) {

        if (!Double.isFinite(rpm)) {
            return;
        }

        double newTarget = Range.clip(
                rpm,
                0,
                MAX_FLYWHEEL_RPM
        );

        if (newTarget <= 0) {

            stopFlywheel();

            return;
        }

        // Do not silently clear a genuine fault.
        if (flywheelEncoderFault) {
            return;
        }

        boolean needsStartup =
                targetRPM <= 0 || lowPowerStopped;

        targetRPM = newTarget;

        if (needsStartup) {
            beginStartup();
        }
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

    public String getFlywheelStatus() {
        return flywheelStatus;
    }

    // =========================================================
    // FLYWHEEL STARTUP
    // =========================================================

    private void beginStartup() {

        double now = System.nanoTime() / 1e9;

        startupActive = true;
        lowPowerStopped = false;

        startupStartTime = now;
        lastEncoderMotionTime = now;

        startupStartPosition = flywheel.getCurrentPosition();
        lastEncoderPosition = startupStartPosition;

        flywheelPower = 0;

        flywheelPID.reset();

        flywheelStatus = "STARTING - BOOST ACTIVE";
        flywheelFaultMessage = "";
    }

    // =========================================================
    // STOP FLYWHEEL
    // =========================================================

    public void stopFlywheel() {

        targetRPM = 0;

        startupActive = false;
        lowPowerStopped = false;
        flywheelEncoderFault = false;

        flywheelPower = 0;

        flywheelStatus = "STOPPED";
        flywheelFaultMessage = "";

        flywheelPID.reset();

        flywheel.setPower(0);

        int position = flywheel.getCurrentPosition();

        lastEncoderPosition = position;
        startupStartPosition = position;

        double now = System.nanoTime() / 1e9;

        startupStartTime = now;
        lastEncoderMotionTime = now;
    }

    // =========================================================
    // FLYWHEEL UPDATE
    // =========================================================

    private void updateFlywheel(double now) {

        int position = flywheel.getCurrentPosition();

        rawEncoderVelocity = flywheel.getVelocity();

        // One-direction flywheel.
        // Preserve signed velocity for telemetry.
        currentRPM = Math.abs(rawEncoderVelocity)
                * 60.0 / FLYWHEEL_TICKS_PER_REV;

        // -------------------------
        // Stopped
        // -------------------------

        if (targetRPM <= 0) {

            flywheelPower = 0;
            flywheel.setPower(0);

            flywheelStatus = "STOPPED";

            return;
        }

        // -------------------------
        // Fault
        // -------------------------

        if (flywheelEncoderFault) {

            flywheelPower = 0;
            flywheel.setPower(0);

            flywheelStatus = "STARTUP / ENCODER FAULT";

            return;
        }

        // -------------------------
        // Low-power stop
        // -------------------------

        if (lowPowerStopped) {

            flywheelPower = 0;
            flywheel.setPower(0);

            return;
        }

        // -------------------------
        // Startup
        // -------------------------

        if (startupActive) {

            flywheelPower = STARTUP_POWER;
            flywheel.setPower(STARTUP_POWER);

            int movedTicks = Math.abs(
                    position - startupStartPosition
            );

            double startupElapsed =
                    now - startupStartTime;

            // Require meaningful time AND actual speed.
            if (startupElapsed >= STARTUP_MIN_TIME
                    && currentRPM >= STARTUP_MIN_RPM) {

                startupActive = false;

                lastEncoderPosition = position;
                lastEncoderMotionTime = now;

                flywheelPID.reset();

                flywheelStatus =
                        "STARTUP COMPLETE - PID ACTIVE";

            } else if (startupElapsed >= STARTUP_TIMEOUT) {

                if (movedTicks < 2) {

                    flywheelEncoderFault = true;

                    flywheelFaultMessage =
                            "NO ENCODER MOVEMENT DURING STARTUP. "
                                    + "Check battery, motor, encoder wiring "
                                    + "and mechanical binding.";

                    flywheelPower = 0;
                    flywheel.setPower(0);

                    flywheelStatus = "STARTUP FAULT";

                    return;

                } else {

                    startupActive = false;

                    lastEncoderPosition = position;
                    lastEncoderMotionTime = now;

                    flywheelPID.reset();

                    flywheelStatus =
                            "STARTUP TIME LIMIT - PID ACTIVE";
                }

            } else {

                flywheelStatus =
                        "STARTING - " + (int) currentRPM + " RPM";

                return;
            }
        }

        // -------------------------
        // Encoder tracking
        // -------------------------

        if (position != lastEncoderPosition) {

            lastEncoderPosition = position;
            lastEncoderMotionTime = now;
        }

        // -------------------------
        // Feedforward + PID
        // -------------------------

        double feedForward =
                FLYWHEEL_KS + FLYWHEEL_KV * targetRPM;

        double output = flywheelPID.updateWithFeedForward(
                targetRPM,
                currentRPM,
                feedForward
        );

        double desiredPower = Range.clip(
                output,
                0.0,
                1.0
        );

        if (currentRPM < targetRPM) {

            desiredPower = Math.max(
                    FLYWHEEL_KS,
                    desiredPower
            );
        }

        desiredPower = Range.clip(
                desiredPower,
                0.0,
                FLYWHEEL_MAX_POWER
        );

        flywheelPower = desiredPower;

        flywheel.setPower(flywheelPower);

        // -------------------------
        // Encoder watchdog
        // -------------------------

        if (now - lastEncoderMotionTime >= NO_MOTION_TIMEOUT) {

            if (flywheelPower >= HIGH_POWER_THRESHOLD) {

                flywheelEncoderFault = true;

                flywheelFaultMessage =
                        "NO ENCODER MOVEMENT WITH HIGH MOTOR POWER. "
                                + "Check encoder, motor, battery and mechanism.";

                flywheelPower = 0;
                flywheel.setPower(0);

                flywheelStatus = "ENCODER / MOTOR FAULT";

                return;

            } else {

                lowPowerStopped = true;

                flywheelPower = 0;
                flywheel.setPower(0);

                flywheelStatus =
                        "STOPPED - INSUFFICIENT POWER OR LOW TARGET";

                return;
            }
        }

        flywheelStatus = "RUNNING - CUSTOM PIDF";
    }

    // =========================================================
    // MANUAL TURRET ROTATION
    // =========================================================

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

        filteredTx = 0;
        hasFilteredTx = false;
        aimInDeadzone = false;

        aimPID.reset();
    }

    // =========================================================
    // AUTOAIM
    // =========================================================

    public void autoAim(boolean hasTarget, double tx) {

        // No valid target.
        if (!hasTarget || !Double.isFinite(tx)) {

            holdSpin();

            return;
        }

        // -----------------------------------------
        // 1. Filter TX to reduce camera jitter.
        // -----------------------------------------

        if (!hasFilteredTx) {

            filteredTx = tx;
            hasFilteredTx = true;

        } else {

            filteredTx += AIM_TX_FILTER_ALPHA
                    * (tx - filteredTx);
        }

        double absoluteTx = Math.abs(filteredTx);

        // -----------------------------------------
        // 2. Deadzone hysteresis.
        //
        // Enter deadzone at 3 degrees.
        // Leave deadzone at 4 degrees.
        // -----------------------------------------

        if (aimInDeadzone) {

            if (absoluteTx >= AIM_DEADZONE_EXIT) {
                aimInDeadzone = false;
            }

        } else {

            if (absoluteTx <= AIM_DEADZONE) {
                aimInDeadzone = true;
            }
        }

        // -----------------------------------------
        // 3. Stop correcting inside deadzone.
        // -----------------------------------------

        if (aimInDeadzone) {

            aimPower = 0;

            aimPID.reset();

            return;
        }

        // -----------------------------------------
        // 4. Normalize TX.
        //
        // 10 degrees = 1 PID input unit.
        // This lets us keep AIM_KP = 0.4.
        // -----------------------------------------

        double normalizedTx =
                filteredTx / AIM_TX_SCALE_DEGREES;

        // -----------------------------------------
        // 5. Calculate PID output.
        // -----------------------------------------

        double output = -aimPID.update(
                0.0,
                normalizedTx
        );

        // -----------------------------------------
        // 6. Limit autoaim power.
        // Manual power is unaffected.
        // -----------------------------------------

        aimPower = Range.clip(
                AIM_SIGN * output * AIM_MULTIPLIER,
                -AIM_AUTO_MAX_POWER,
                AIM_AUTO_MAX_POWER
        );
    }

    // =========================================================
    // HOLD / RESET AUTOAIM
    // =========================================================

    public void holdSpin() {

        aimPower = 0;

        filteredTx = 0;
        hasFilteredTx = false;

        aimInDeadzone = false;

        aimPID.reset();
    }

    // =========================================================
    // AIM DIAGNOSTICS
    // =========================================================

    public double getFilteredAimTx() {
        return filteredTx;
    }

    public boolean isAimInDeadzone() {
        return aimInDeadzone;
    }

    public double getSpinPower() {
        return spinPower;
    }

    // =========================================================
    // MAIN UPDATE
    // =========================================================

    public void update() {

        double now = System.nanoTime() / 1e9;

        // Flywheel update.
        updateFlywheel(now);

        // Manual control takes priority over autoaim.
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

        // Clear one-loop autoaim command.
        aimPower = 0;
    }
}
