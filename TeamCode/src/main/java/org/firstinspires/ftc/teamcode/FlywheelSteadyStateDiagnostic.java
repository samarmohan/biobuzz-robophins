
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp(name = "Flywheel Steady State Diagnostic", group = "Diagnostics")
public class FlywheelSteadyStateDiagnostic extends LinearOpMode {

    private static final double TICKS_PER_REV = 28.0;

    private static final double[] TEST_POWERS = {
            0.20, 0.25, 0.30, 0.35
    };

    private static final int MAX_TEST_SECONDS = 10;

    private static final double STOP_RPM_THRESHOLD = 12.0;

    private static final double STABILITY_PERCENT = 0.05;

    private static final double STABILITY_MIN_RPM = 15.0;

    private boolean waitForRest(DcMotorEx motor) {

        motor.setPower(0);

        long start = System.nanoTime();
        long quietSince = -1;

        int lastPosition = motor.getCurrentPosition();

        while (opModeIsActive()) {

            long now = System.nanoTime();

            double rpm = Math.abs(motor.getVelocity())
                    * 60.0 / TICKS_PER_REV;

            int position = motor.getCurrentPosition();

            boolean stopped =
                    rpm < STOP_RPM_THRESHOLD
                            && position == lastPosition;

            if (stopped) {

                if (quietSince < 0) {
                    quietSince = now;
                }

                if ((now - quietSince) / 1e9 >= 1.0) {
                    return true;
                }

            } else {

                quietSince = -1;
            }

            lastPosition = position;

            if ((now - start) / 1e9 > 20.0) {
                return false;
            }

            telemetry.addLine("WAITING FOR FLYWHEEL TO STOP");
            telemetry.addData("Current RPM", "%.1f", rpm);
            telemetry.addData("Encoder Position", position);
            telemetry.update();

            sleep(50);
        }

        return false;
    }

    @Override
    public void runOpMode() {

        DcMotorEx motor = hardwareMap.get(
                DcMotorEx.class,
                "flywheel"
        );

        motor.setPower(0);
        motor.setDirection(DcMotorSimple.Direction.FORWARD);
        motor.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT
        );
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        telemetry.addLine("FLYWHEEL STEADY STATE TEST");
        telemetry.addLine("");
        telemetry.addLine("Power levels: 20%, 25%, 30%, 35%");
        telemetry.addLine("Maximum test duration: 10 seconds each");
        telemetry.addLine("");
        telemetry.addLine("Remove game pieces.");
        telemetry.addLine("Secure flywheel behind its guard.");
        telemetry.addLine("Keep hands clear.");
        telemetry.addLine("");
        telemetry.addLine("Press START to begin.");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            return;
        }

        int successfulTests = 0;

        try {

            for (double power : TEST_POWERS) {

                if (!opModeIsActive()) {
                    break;
                }

                telemetry.clearAll();
                telemetry.addData("Next test power", "%.0f%%", power * 100);
                telemetry.addLine("Waiting for flywheel to stop...");
                telemetry.update();

                if (!waitForRest(motor)) {

                    telemetry.addLine("TEST ABORTED");
                    telemetry.addLine(
                            "Flywheel did not reach a confirmed stop."
                    );
                    telemetry.update();

                    break;
                }

                motor.setPower(power);

                int previousPosition =
                        motor.getCurrentPosition();

                double previousWindowRPM = -1;
                double lastWindowRPM = 0;

                int stableWindows = 0;
                int totalTicks = 0;

                boolean stable = false;

                for (int second = 1;
                     second <= MAX_TEST_SECONDS;
                     second++) {

                    if (!opModeIsActive()) {
                        break;
                    }

                    long windowStart = System.nanoTime();

                    while (opModeIsActive()
                            && (System.nanoTime() - windowStart) / 1e9 < 1.0) {

                        double rawRPM = Math.abs(motor.getVelocity())
                                * 60.0 / TICKS_PER_REV;

                        telemetry.addLine("FLYWHEEL SPINNING UP");
                        telemetry.addData("Test Power", "%.0f%%", power * 100);
                        telemetry.addData("Time", "%d / %d sec",
                                second, MAX_TEST_SECONDS);
                        telemetry.addData("Live RPM", "%.1f", rawRPM);
                        telemetry.update();

                        sleep(50);
                    }

                    if (!opModeIsActive()) {
                        break;
                    }

                    long windowEnd = System.nanoTime();

                    int currentPosition =
                            motor.getCurrentPosition();

                    int deltaTicks =
                            currentPosition - previousPosition;

                    totalTicks += deltaTicks;

                    double elapsed =
                            (windowEnd - windowStart) / 1e9;

                    double windowRPM =
                            Math.abs(deltaTicks) * 60.0
                                    / (TICKS_PER_REV * elapsed);

                    lastWindowRPM = windowRPM;

                    if (previousWindowRPM >= 0) {

                        double tolerance = Math.max(
                                STABILITY_MIN_RPM,
                                previousWindowRPM * STABILITY_PERCENT
                        );

                        if (Math.abs(windowRPM - previousWindowRPM)
                                <= tolerance) {

                            stableWindows++;

                        } else {

                            stableWindows = 0;
                        }
                    }

                    previousWindowRPM = windowRPM;
                    previousPosition = currentPosition;

                    telemetry.addLine("========== POWER TEST ==========");
                    telemetry.addData("Power", "%.0f%%", power * 100);
                    telemetry.addData("Elapsed", "%d sec", second);
                    telemetry.addData("RPM (1-sec average)", "%.1f",
                            windowRPM);
                    telemetry.addData("Raw Encoder Velocity", "%.1f",
                            motor.getVelocity());
                    telemetry.addData("Encoder Delta", deltaTicks);
                    telemetry.addData("Total Encoder Counts", totalTicks);

                    if (second >= 5 && stableWindows >= 2) {

                        stable = true;

                        telemetry.addLine("RPM STABILIZED");
                        telemetry.update();

                        break;
                    }

                    telemetry.addData(
                            "Status",
                            "STILL ACCELERATING / CHECKING"
                    );

                    telemetry.update();
                }

                motor.setPower(0);

                boolean countsDetected = Math.abs(totalTicks) >= 2;

                if (countsDetected) {
                    successfulTests++;
                }

                telemetry.addLine("========== FINAL TEST RESULT ==========");
                telemetry.addData("Power", "%.0f%%", power * 100);
                telemetry.addData("Last 1-sec RPM", "%.1f", lastWindowRPM);
                telemetry.addData("Encoder Counts", totalTicks);
                telemetry.addData("Encoder", countsDetected
                        ? "COUNTS DETECTED"
                        : "NO COUNTS");
                telemetry.addData("Stability", stable
                        ? "STABLE"
                        : "NOT STABLE WITHIN 10 SEC");

                telemetry.update();

                sleep(1500);
            }

            motor.setPower(0);

            telemetry.addLine("========== DIAGNOSTIC COMPLETE ==========");
            telemetry.addData("Tests With Counts",
                    successfulTests + " / " + TEST_POWERS.length);
            telemetry.addLine("Review the RPM and stability results.");
            telemetry.update();

            while (opModeIsActive()) {
                sleep(50);
            }

        } finally {

            motor.setPower(0);
        }
    }
}
