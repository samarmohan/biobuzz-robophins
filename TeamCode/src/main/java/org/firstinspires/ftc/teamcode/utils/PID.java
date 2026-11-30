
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
    private boolean flywheel = false;

    private static final double MAX_INTEGRAL = 3000.0;

    public PID(
            double p,
            double i,
            double d,
            double f,
            double deadzone
    ) {

        kP = p;
        kI = i;
        kD = d;
        kF = f;

        this.deadzone = Math.max(0, deadzone);

        reset();
    }

    // Standard PIDF update.
    public double update(double target, double current) {

        double error = target - current;

        double feedForward;

        if (flywheel) {
            feedForward = kF;
        } else {
            feedForward = Math.abs(error) > deadzone
                    ? kF * Math.signum(error)
                    : 0.0;
        }

        return updateWithFeedForward(
                target,
                current,
                feedForward
        );
    }

    // PIDF with externally calculated feedforward.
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

        double pTerm = kP * error;
        double dTerm = kD * derivative;

        // Candidate integral.
        double candidateIntegral = Range.clip(
                integral + error * dt,
                -MAX_INTEGRAL,
                MAX_INTEGRAL
        );

        double candidateOutput =
                feedForward
                        + pTerm
                        + kI * candidateIntegral
                        + dTerm;

        // Anti-windup:
        // Do not integrate further into output saturation.
        boolean pushingHigh =
                candidateOutput > 1.0 && error > 0;

        boolean pushingLow =
                candidateOutput < -1.0 && error < 0;

        if (!pushingHigh && !pushingLow) {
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

    public void setFlywheel(boolean flywheel) {
        this.flywheel = flywheel;
    }
}
