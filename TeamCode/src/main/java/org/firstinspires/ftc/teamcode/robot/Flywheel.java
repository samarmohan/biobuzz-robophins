package org.firstinspires.ftc.teamcode.robot;

import static org.firstinspires.ftc.teamcode.utils.TeleOpConstants.*;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.utils.PID;

/**
 * One-direction shooter flywheel.
 *
 * STOPPED            target is 0, motor off
 * STARTING           fixed boost power until the wheel is clearly turning
 * RUNNING            the target eases up to the requested RPM and a PI + feedforward loop holds it
 * LOW_POWER_STOPPED  watchdog: encoder not moving at low power, so we shut off (setting a new target restarts)
 * FAULT              watchdog: encoder not moving at high power, so we shut off until stop() clears it
 */
public class Flywheel {

    public enum State { STOPPED, STARTING, RUNNING, LOW_POWER_STOPPED, FAULT }

    private final DcMotorEx motor;
    private final PID pid = new PID(
            POLLEN_FLYWHEEL_KP,
            POLLEN_FLYWHEEL_KI,
            POLLEN_FLYWHEEL_KD,
            POLLEN_FLYWHEEL_KF,
            POLLEN_FLYWHEEL_DEADZONE);

    private State state = State.STOPPED;
    private String faultMessage = "";

    private double targetRPM = 0;
    private double rampedTargetRPM = 0;   // eases toward targetRPM so the wheel doesn't jump
    private double currentRPM = 0;
    private double power = 0;

    // Timing and encoder bookkeeping
    private double lastUpdateTime;
    private double startupStartTime;
    private int startupStartPosition;
    private double lastMotionTime;
    private int lastPosition;

    public Flywheel(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, "flywheel");

        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setDirection(DcMotorSimple.Direction.FORWARD);
        motor.setPower(0);

        resetTracking();
    }

    // ---------------------------------------------------------------------------------------
    // Controls
    // ---------------------------------------------------------------------------------------

    public void setTargetRPM(double rpm) {
        if (!Double.isFinite(rpm)) {
            return;
        }

        double newTarget = Range.clip(rpm, 0, MAX_FLYWHEEL_RPM);

        if (newTarget <= 0) {
            stop();
            return;
        }

        if (state == State.FAULT) {
            return; // only stop() clears a fault
        }

        boolean needsStartup = state == State.STOPPED || state == State.LOW_POWER_STOPPED;
        targetRPM = newTarget;

        if (needsStartup) {
            beginStartup();
        }
    }

    public void adjustTargetRPM(double delta) {
        setTargetRPM(targetRPM + delta);
    }

    /** Turns the flywheel off and clears any fault. */
    public void stop() {
        state = State.STOPPED;
        faultMessage = "";

        targetRPM = 0;
        rampedTargetRPM = 0;
        power = 0;

        pid.reset();
        motor.setPower(0);
        resetTracking();
    }

    // ---------------------------------------------------------------------------------------
    // Update (call every loop)
    // ---------------------------------------------------------------------------------------

    public void update() {
        double now = now();

        double dt = now - lastUpdateTime;
        lastUpdateTime = now;
        if (!Double.isFinite(dt) || dt <= 0) {
            dt = 0.02;
        }
        dt = Range.clip(dt, 0.005, 0.05);

        int position = motor.getCurrentPosition();
        currentRPM = Math.abs(motor.getVelocity()) * 60.0 / FLYWHEEL_TICKS_PER_REV; // one direction only

        if (state == State.STARTING) {
            updateStartup(now, position);
        }
        // Startup can finish and hand over to RUNNING in the same loop
        if (state == State.RUNNING) {
            updateRunning(now, dt, position);
        }
        // Every other state means the motor is off
        if (state != State.STARTING && state != State.RUNNING) {
            power = 0;
        }

        motor.setPower(power);
    }

    private void beginStartup() {
        state = State.STARTING;
        faultMessage = "";

        rampedTargetRPM = 0;
        power = 0;

        pid.reset();
        resetTracking();
    }

    private void updateStartup(double now, int position) {
        power = FLYWHEEL_STARTUP_POWER;

        double elapsed = now - startupStartTime;
        long movedTicks = Math.abs((long) position - startupStartPosition);

        boolean upToSpeed = elapsed >= FLYWHEEL_STARTUP_MIN_TIME && currentRPM >= FLYWHEEL_STARTUP_MIN_RPM;
        boolean timedOut = elapsed >= FLYWHEEL_STARTUP_TIMEOUT;

        if (upToSpeed) {
            finishStartup(now, position);
        } else if (timedOut) {
            if (movedTicks < 2) {
                fault("NO ENCODER MOVEMENT DURING STARTUP. Check battery, motor, encoder and mechanism.");
            } else {
                finishStartup(now, position); // the encoder is moving, so let the PID take over anyway
            }
        }
    }

    private void finishStartup(double now, int position) {
        state = State.RUNNING;
        rampedTargetRPM = currentRPM;

        lastPosition = position;
        lastMotionTime = now;

        pid.reset();
    }

    private void updateRunning(double now, double dt, int position) {
        // Remember when the encoder last moved (for the watchdog below)
        if (position != lastPosition) {
            lastPosition = position;
            lastMotionTime = now;
        }

        rampedTargetRPM = approach(rampedTargetRPM, targetRPM, FLYWHEEL_TARGET_RAMP_RPM_PER_SEC * dt);

        double output = pid.updateWithFeedForward(rampedTargetRPM, currentRPM, POLLEN_FLYWHEEL_KF);
        power = Range.clip(output, 0.0, 1.0);

        // Keep enough power to keep accelerating while below the target
        if (currentRPM < rampedTargetRPM) {
            power = Math.max(FLYWHEEL_MIN_RUNNING_POWER, power);
        }
        power = Range.clip(power, 0.0, FLYWHEEL_MAX_POWER);

        checkWatchdog(now);
    }

    /** Shuts the flywheel off if the encoder stops moving. */
    private void checkWatchdog(double now) {
        if (now - lastMotionTime < FLYWHEEL_NO_MOTION_TIMEOUT) {
            return;
        }

        if (power >= FLYWHEEL_HIGH_POWER_THRESHOLD) {
            fault("NO ENCODER MOVEMENT WITH HIGH POWER. Check motor, encoder, battery and mechanism.");
        } else {
            state = State.LOW_POWER_STOPPED;
            power = 0;
        }
    }

    private void fault(String message) {
        state = State.FAULT;
        faultMessage = message;
        power = 0;
    }

    // ---------------------------------------------------------------------------------------
    // Getters
    // ---------------------------------------------------------------------------------------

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
        return power;
    }

    public State getState() {
        return state;
    }

    public boolean hasFault() {
        return state == State.FAULT;
    }

    public String getFaultMessage() {
        return faultMessage;
    }

    /** Human-readable status for telemetry. */
    public String getStatus() {
        switch (state) {
            case STARTING:
                return "STARTING - " + (int) currentRPM + " RPM";
            case RUNNING:
                return "RUNNING";
            case LOW_POWER_STOPPED:
                return "STOPPED - INSUFFICIENT POWER";
            case FAULT:
                return "ENCODER FAULT";
            default:
                return "STOPPED";
        }
    }

    // ---------------------------------------------------------------------------------------
    // Helpers
    // ---------------------------------------------------------------------------------------

    /** Restarts the timers and encoder reference points from "now". */
    private void resetTracking() {
        double now = now();
        int position = motor.getCurrentPosition();

        lastUpdateTime = now;
        startupStartTime = now;
        lastMotionTime = now;

        startupStartPosition = position;
        lastPosition = position;
    }

    /** Moves value toward goal by at most maxStep. */
    private static double approach(double value, double goal, double maxStep) {
        if (value < goal) {
            return Math.min(goal, value + maxStep);
        }
        if (value > goal) {
            return Math.max(goal, value - maxStep);
        }
        return value;
    }

    private static double now() {
        return System.nanoTime() / 1e9;
    }
}