
package org.firstinspires.ftc.teamcode.utils;

import com.qualcomm.robotcore.util.Range;

public class PID {

    private final double kP;
    private final double kI;
    private final double kD;
    private final double kF;
    private final double deadzone;

    private double integral = 0;
    private double lastError = 0;
    private double lastTime = 0;

    private boolean hasLastError = false;

    public PID(double p, double i, double d, double f, double deadzone) {
        this.kP = p;
        this.kI = i;
        this.kD = d;
        this.kF = f;
        this.deadzone = Math.max(0, deadzone);

        reset();
    }

    // Standard PIDF update.
    // Feedforward acts in the direction of the error.
    public double update(double target, double current) {

        double error = target - current;

        double ff = Math.abs(error) > deadzone
                ? kF * Math.signum(error)
                : 0.0;

        return updateWithFeedForward(target, current, ff);
    }

    // PID update with externally calculated feedforward.
    // Used by the flywheel because its feedforward depends on target RPM.
    public double updateWithFeedForward(
            double target,
            double current,
            double feedForward
    ) {

        if (!Double.isFinite(target)
                || !Double.isFinite(current)
                || !Double.isFinite(feedForward)) {
            reset();
            return 0;
        }

        double now = System.nanoTime() / 1e9;
        double dt = now - lastTime;
        lastTime = now;

        // Protect against bad timing.
        if (!Double.isFinite(dt) || dt <= 0) {
            dt = 0.02;
        }

        dt = Range.clip(dt, 0.005, 0.1);

        double error = target - current;

        if (Math.abs(error) < deadzone) {
            error = 0;
        }

        // Derivative.
        double derivative = 0;

        if (hasLastError) {
            derivative = (error - lastError) / dt;
        }

        lastError = error;
        hasLastError = true;

        // Candidate integral.
        double candidateIntegral = Range.clip(
                integral + error * dt,
                -10000,
                10000
        );

        double pTerm = kP * error;
        double dTerm = kD * derivative;

        double candidateOutput =
                feedForward
                        + pTerm
                        + kI * candidateIntegral
                        + dTerm;

        // Anti-windup.
        if (candidateOutput <= 1.0
                && candidateOutput >= -1.0) {
            integral = candidateIntegral;
        }

        double output =
                feedForward
                        + pTerm
                        + kI * integral
                        + dTerm;

        return Range.clip(output, -1.0, 1.0);
    }

    public void reset() {
        integral = 0;
        lastError = 0;
        lastTime = System.nanoTime() / 1e9;
        hasLastError = false;
    }
}
