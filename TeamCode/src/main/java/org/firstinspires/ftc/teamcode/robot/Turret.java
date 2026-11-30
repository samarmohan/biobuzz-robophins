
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
    // FLYWHEEL STATE
    // =========================================================

    private double targetRPM = 0;
    private double rampedTargetRPM = 0;

    private double currentRPM = 0;
    private double rawEncoderVelocity = 0;
    private double flywheelPower = 0;

    private int startupStartPosition = 0;
    private int lastEncoderPosition = 0;

    private double startupStartTime = 0;
    private double lastEncoderMotionTime = 0;
    private double lastFlywheelUpdateTime = 0;

    private boolean startupActive = false;
    private boolean flywheelEncoderFault = false;
    private boolean lowPowerStopped = false;

    private String flywheelStatus = "STOPPED";
    private String flywheelFaultMessage = "";

    // =========================================================
    // TURRET AIM CONFIGURATION
    // =========================================================

    private static final double AIM_MAX_POWER = 1.0;
    private static final double AIM_SIGN = 1.0;
    private static final double AIM_MULTIPLIER = 1.0;

    private double filteredTx = 0;
    private boolean hasFilteredTx = false;
    private boolean aimInDeadzone = false;

    private double aimPower = 0;
    private double manualPower = 0;
    private double spinPower = 0;

    // =========================================================
    // CONSTRUCTOR
    // =========================================================

    public Turret(HardwareMap hardwareMap) {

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

        flywheelPID = new PID(
                POLLEN_FLYWHEEL_KP,
                POLLEN_FLYWHEEL_KI,
                POLLEN_FLYWHEEL_KD,
                POLLEN_FLYWHEEL_KF,
                POLLEN_FLYWHEEL_DEADZONE
        );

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
        lastFlywheelUpdateTime = now;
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

    public double getRampedTargetRPM() {
        return rampedTargetRPM;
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
    // STARTUP
    // =========================================================

    private void beginStartup() {

        double now = System.nanoTime() / 1e9;

        startupActive = true;
        lowPowerStopped = false;

        startupStartTime = now;
        lastEncoderMotionTime = now;
        lastFlywheelUpdateTime = now;

        startupStartPosition = flywheel.getCurrentPosition();
        lastEncoderPosition = startupStartPosition;

        rampedTargetRPM = 0;

        flywheelPower = 0;

        flywheelPID.reset();

        flywheelStatus = "STARTING";
        flywheelFaultMessage = "";
    }

    // =========================================================
    // STOP
    // =========================================================

    public void stopFlywheel() {

        targetRPM = 0;
        rampedTargetRPM = 0;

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
        lastFlywheelUpdateTime = now;
    }

    // =========================================================
    // FLYWHEEL UPDATE
    // =========================================================

    private void updateFlywheel(double now) {

        double dt = now - lastFlywheelUpdateTime;

        lastFlywheelUpdateTime = now;

        if (!Double.isFinite(dt) || dt <= 0) {
            dt = 0.02;
        }

        dt = Range.clip(dt, 0.005, 0.05);

        int position = flywheel.getCurrentPosition();

        rawEncoderVelocity = flywheel.getVelocity();

        // One-direction flywheel: use speed magnitude.
        // Preserve signed encoder velocity for diagnostics.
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

            flywheelStatus = "ENCODER FAULT";

            return;
        }

        // -------------------------
        // Low power stopped
        // -------------------------

        if (lowPowerStopped) {

            flywheelPower = 0;
            flywheel.setPower(0);

            return;
        }

        // =====================================================
        // STARTUP BOOST
        // =====================================================

        if (startupActive) {

            flywheelPower = FLYWHEEL_STARTUP_POWER;
            flywheel.setPower(flywheelPower);

            int movedTicks = (int) Math.abs(
                    (long) position - startupStartPosition
            );

            double startupElapsed =
                    now - startupStartTime;

            boolean startupReady =
                    startupElapsed >= FLYWHEEL_STARTUP_MIN_TIME
                            && currentRPM >= FLYWHEEL_STARTUP_MIN_RPM;

            boolean startupTimedOut =
                    startupElapsed >= FLYWHEEL_STARTUP_TIMEOUT;

            if (startupReady) {

                startupActive = false;

                rampedTargetRPM = currentRPM;

                lastEncoderPosition = position;
                lastEncoderMotionTime = now;

                flywheelPID.reset();

                flywheelStatus = "STARTUP COMPLETE";

            } else if (startupTimedOut) {

                if (movedTicks < 2) {

                    flywheelEncoderFault = true;

                    flywheelFaultMessage =
                            "NO ENCODER MOVEMENT DURING STARTUP. "
                                    + "Check battery, motor, encoder and mechanism.";

                    flywheelPower = 0;
                    flywheel.setPower(0);

                    flywheelStatus = "STARTUP FAULT";

                    return;
                }

                // Encoder is moving. Let PID take over even if
                // the startup speed threshold was not reached.
                startupActive = false;

                rampedTargetRPM = currentRPM;

                lastEncoderPosition = position;
                lastEncoderMotionTime = now;

                flywheelPID.reset();

                flywheelStatus = "STARTUP TIME LIMIT";
            } else {

                flywheelStatus =
                        "STARTING - " + (int) currentRPM + " RPM";

                return;
            }
        }

        // =====================================================
        // ENCODER MOTION MONITORING
        // =====================================================

        if (position != lastEncoderPosition) {

            lastEncoderPosition = position;
            lastEncoderMotionTime = now;
        }

        // =====================================================
        // RAMPED TARGET RPM
        // =====================================================

        double maxRPMChange =
                FLYWHEEL_TARGET_RAMP_RPM_PER_SEC * dt;

        if (rampedTargetRPM < targetRPM) {

            rampedTargetRPM = Math.min(
                    targetRPM,
                    rampedTargetRPM + maxRPMChange
            );

        } else if (rampedTargetRPM > targetRPM) {

            rampedTargetRPM = Math.max(
                    targetRPM,
                    rampedTargetRPM - maxRPMChange
            );
        }

        // =====================================================
        // CUSTOM PI + FEEDFORWARD
        // =====================================================

        double feedForward =
                POLLEN_FLYWHEEL_KS
                        + POLLEN_FLYWHEEL_KV * rampedTargetRPM;

        double output = flywheelPID.updateWithFeedForward(
                rampedTargetRPM,
                currentRPM,
                feedForward
        );

        double desiredPower = Range.clip(
                output,
                0.0,
                1.0
        );

        // Maintain enough power to keep accelerating while
        // below the ramped target.
        if (currentRPM < rampedTargetRPM) {

            desiredPower = Math.max(
                    FLYWHEEL_MIN_RUNNING_POWER,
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

        // =====================================================
        // ENCODER WATCHDOG
        // =====================================================

        if (now - lastEncoderMotionTime
                >= FLYWHEEL_NO_MOTION_TIMEOUT) {

            if (flywheelPower >= FLYWHEEL_HIGH_POWER_THRESHOLD) {

                flywheelEncoderFault = true;

                flywheelFaultMessage =
                        "NO ENCODER MOVEMENT WITH HIGH POWER. "
                                + "Check motor, encoder, battery and mechanism.";

                flywheelPower = 0;
                flywheel.setPower(0);

                flywheelStatus = "ENCODER / MOTOR FAULT";

                return;

            } else {

                lowPowerStopped = true;

                flywheelPower = 0;
                flywheel.setPower(0);

                flywheelStatus =
                        "STOPPED - INSUFFICIENT POWER";

                return;
            }
        }

        flywheelStatus = "RUNNING - CUSTOM PI";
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

        if (!hasTarget || !Double.isFinite(tx)) {

            holdSpin();

            return;
        }

        // Smooth TX.
        if (!hasFilteredTx) {

            filteredTx = tx;
            hasFilteredTx = true;

        } else {

            filteredTx += AIM_TX_FILTER_ALPHA
                    * (tx - filteredTx);
        }

        double absoluteTx = Math.abs(filteredTx);

        // Deadzone hysteresis.
        if (aimInDeadzone) {

            if (absoluteTx >= AIM_DEADZONE_EXIT) {
                aimInDeadzone = false;
            }

        } else {

            if (absoluteTx <= AIM_DEADZONE) {
                aimInDeadzone = true;
            }
        }

        if (aimInDeadzone) {

            aimPower = 0;
            aimPID.reset();

            return;
        }

        // Normalize 10 degrees to one PID unit.
        // This allows numeric AIM_KP = 0.4 while retaining
        // the effective gain of 0.04 per degree.
        double normalizedTx =
                filteredTx / AIM_TX_SCALE_DEGREES;

        double output = -aimPID.update(
                0.0,
                normalizedTx
        );

        aimPower = Range.clip(
                AIM_SIGN * output * AIM_MULTIPLIER,
                -AIM_AUTO_MAX_POWER,
                AIM_AUTO_MAX_POWER
        );
    }

    // =========================================================
    // HOLD AUTOAIM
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

        updateFlywheel(now);

        // Manual control takes priority.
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

        aimPower = 0;
    }
}
