
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.robot.Robot;

import static org.firstinspires.ftc.teamcode.utils.TeleOpConstants.*;

@TeleOp(name = "DriveTeleOpUpdated")
public class DriveTeleOp extends OpMode {

    private Robot r;

    public Gamepad currentGamepad1 = new Gamepad();
    public Gamepad currentGamepad2 = new Gamepad();

    public Gamepad previousGamepad1 = new Gamepad();
    public Gamepad previousGamepad2 = new Gamepad();

    private boolean shooting = false;

    // =========================================================
    // INIT
    // =========================================================

    @Override
    public void init() {

        r = new Robot(hardwareMap);

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        // Do not start the flywheel timer during INIT.
        // Target is applied when TeleOp actually starts.
    }

    // =========================================================
    // START
    // =========================================================

    @Override
    public void start() {

        telemetry.setMsTransmissionInterval(10);

        r.drivetrain.resetFieldCentric();

        r.limelight.setPipeline(1);
        r.limelight.start();

        // Start the flywheel at 3180 RPM.
        r.turret.setTargetRPM(DEFAULT_FLYWHEEL_RPM);

        // Begin kickup reverse preload.
        shooting = false;
        r.kickup.push();
    }

    // =========================================================
    // STOP
    // =========================================================

    @Override
    public void stop() {

        r.limelight.stop();

        r.turret.stopFlywheel();
        r.turret.stopRotation();
        r.turret.holdSpin();
        r.turret.update();

        r.kickup.stop();
        r.intake.off();

        shooting = false;
    }

    // =========================================================
    // MAIN LOOP
    // =========================================================

    @Override
    public void loop() {

        previousGamepad1.copy(currentGamepad1);
        previousGamepad2.copy(currentGamepad2);

        currentGamepad1.copy(gamepad1);
        currentGamepad2.copy(gamepad2);

        drive();
        aim();
        turret();
        intake();
        shoot();
        telemetry();
    }

    // =========================================================
    // BATTERY VOLTAGE
    // =========================================================

    private double getBatteryVoltage() {

        double lowestVoltage = Double.POSITIVE_INFINITY;

        for (VoltageSensor sensor : hardwareMap.voltageSensor) {

            double voltage = sensor.getVoltage();

            if (Double.isFinite(voltage) && voltage > 0) {

                lowestVoltage = Math.min(
                        lowestVoltage,
                        voltage
                );
            }
        }

        return Double.isFinite(lowestVoltage)
                ? lowestVoltage
                : 0.0;
    }

    // =========================================================
    // DRIVETRAIN
    // =========================================================

    public void drive() {

        double y = -currentGamepad1.left_stick_y;
        double x = currentGamepad1.left_stick_x;
        double rx = currentGamepad1.right_stick_x;

        // D-pad is reserved for RPM control.
        r.drivetrain.drive(
                y,
                -x,
                -rx,
                0
        );

        if (currentGamepad1.options &&
                !previousGamepad1.options) {

            r.drivetrain.resetFieldCentric();
        }
    }

    // =========================================================
    // INTAKE
    // =========================================================

    public void intake() {

        if (currentGamepad1.a) {

            r.intake.on();

        } else if (currentGamepad1.b) {

            r.intake.off();

        } else if (currentGamepad1.y) {

            r.intake.out();
        }
    }

    // =========================================================
    // KICKUP - HOLD TO SHOOT
    // =========================================================

    public void shoot() {

        if (currentGamepad1.right_trigger > 0.5) {

            shooting = true;
            r.kickup.shoot();

        } else {

            shooting = false;
            r.kickup.push();
        }
    }

    // =========================================================
    // LIMELIGHT AUTOAIM
    // =========================================================

    public void aim() {

        r.limelight.update();

        if (currentGamepad1.left_trigger > 0.5) {

            boolean hasTarget = r.limelight.hasTarget();

            double combinedTx =
                    r.limelight.getCombinedBlueHiveTx();

            r.turret.autoAim(
                    hasTarget,
                    combinedTx
            );

        } else if (previousGamepad1.left_trigger > 0.5) {

            r.turret.holdSpin();
        }
    }

    // =========================================================
    // TURRET / FLYWHEEL
    // =========================================================

    public void turret() {

        // Gamepad 1: Coarse RPM adjustment.

        if (currentGamepad1.dpad_up &&
                !previousGamepad1.dpad_up) {

            r.turret.adjustTargetRPM(RPM_INCREMENT);
        }

        if (currentGamepad1.dpad_down &&
                !previousGamepad1.dpad_down) {

            r.turret.adjustTargetRPM(-RPM_INCREMENT);
        }

        // Gamepad 1: Fine RPM adjustment.

        if (currentGamepad1.dpad_right &&
                !previousGamepad1.dpad_right) {

            r.turret.adjustTargetRPM(FINE_RPM_INCREMENT);
        }

        if (currentGamepad1.dpad_left &&
                !previousGamepad1.dpad_left) {

            r.turret.adjustTargetRPM(-FINE_RPM_INCREMENT);
        }

        // Gamepad 2: Coarse RPM adjustment.

        if (currentGamepad2.y &&
                !previousGamepad2.y) {

            r.turret.adjustTargetRPM(RPM_INCREMENT);
        }

        if (currentGamepad2.a &&
                !previousGamepad2.a) {

            r.turret.adjustTargetRPM(-RPM_INCREMENT);
        }

        // Gamepad 2 B: Stop flywheel.

        if (currentGamepad2.b &&
                !previousGamepad2.b) {

            r.turret.stopFlywheel();
        }

        r.turret.update();
    }

    // =========================================================
    // TELEMETRY
    // =========================================================

    public void telemetry() {

        // =====================================================
        // FLYWHEEL - VERY TOP
        // =====================================================

        telemetry.addLine("========== FLYWHEEL RPM ==========");
        telemetry.addData("Flywheel Error", r.turret.getRPM() - r.turret.getTargetRPM());


        telemetry.addData(
                "TARGET RPM",
                "%.0f",
                r.turret.getTargetRPM()
        );

        telemetry.addData(
                "ACTUAL RPM",
                "%.0f",
                r.turret.getRPM()
        );

        telemetry.addData(
                "RAMPED TARGET RPM",
                "%.0f",
                r.turret.getRampedTargetRPM()
        );

        telemetry.addData(
                "FLYWHEEL POWER",
                "%.3f",
                r.turret.getPower()
        );

        telemetry.addData(
                "BATTERY VOLTAGE",
                "%.2f V",
                getBatteryVoltage()
        );

        telemetry.addData(
                "FLYWHEEL STATE",
                r.turret.getFlywheelStatus()
        );

        telemetry.addData(
                "ENCODER FAULT",
                r.turret.hasFlywheelEncoderFault()
                        ? "FAULT" : "NONE"
        );

        telemetry.addData(
                "FAULT DETAILS",
                r.turret.getFlywheelFaultMessage()
        );

        // =====================================================
        // APRILTAG AREA - 2 HZ
        // =====================================================

        r.limelight.addAreaTelemetry(telemetry);

        // =====================================================
        // LIMELIGHT DIAGNOSTICS
        // =====================================================

        telemetry.addLine("========== LIMELIGHT DIAGNOSTICS ==========");

        telemetry.addData(
                "LL Connected",
                r.limelight.isConnected()
        );

        telemetry.addData(
                "LL Running",
                r.limelight.isRunning()
        );

        telemetry.addData(
                "Requested Pipeline",
                r.limelight.getRequestedPipeline()
        );

        telemetry.addData(
                "Pipeline Switch Accepted",
                r.limelight.wasPipelineSwitchAccepted()
        );

        telemetry.addData(
                "Actual Result Pipeline",
                r.limelight.getResultPipelineIndex()
        );

        telemetry.addData(
                "Result Valid",
                r.limelight.isResultValid()
        );

        telemetry.addData(
                "Result Staleness",
                "%d ms",
                r.limelight.getResultStaleness()
        );

        telemetry.addLine("--- RAW SDK DETECTIONS ---");

        telemetry.addData(
                "Raw SDK Tag Count",
                r.limelight.getRawDetectedTagCount()
        );

        telemetry.addData(
                "Raw SDK Tag IDs",
                r.limelight.getRawDetectedTagIDs()
        );

        telemetry.addData(
                "Raw Tag TX/TY",
                r.limelight.getRawTagDetails()
        );

        telemetry.addLine("--- SELECTED BLUE HIVE GROUP ---");

        telemetry.addData(
                "Selected Tag Count",
                r.limelight.getDetectedTagCount()
        );

        telemetry.addData(
                "Selected Tag IDs",
                r.limelight.getSelectedTagIDs()
        );

        telemetry.addData(
                "Combined TX",
                "%.2f degrees",
                r.limelight.getCombinedBlueHiveTx()
        );

        telemetry.addData(
                "Limelight Debug",
                r.limelight.debug()
        );

        // =====================================================
        // KICKUP
        // =====================================================

        telemetry.addLine("========== KICKUP ==========");

        telemetry.addData(
                "Kickup Mode",
                shooting ? "SHOOTING - HELD" : "REVERSE PRELOAD"
        );

        telemetry.addData(
                "Kickup Power",
                shooting
                        ? r.kickup.getShootPower()
                        : r.kickup.getPreloadPower()
        );

        // =====================================================
        // AUTO AIM
        // =====================================================

        telemetry.addLine("========== AUTO AIM ==========");

        telemetry.addData(
                "AutoAim",
                currentGamepad1.left_trigger > 0.5
                        ? "ACTIVE" : "INACTIVE"
        );

        telemetry.addData(
                "Pipeline TX",
                "%.2f",
                r.limelight.getPipelineTx()
        );

        telemetry.addData(
                "Pipeline TY",
                "%.2f",
                r.limelight.getPipelineTy()
        );

        telemetry.addData(
                "Turret Spin Power",
                "%.3f",
                r.turret.getSpinPower()
        );

        telemetry.addData(
                "Filtered Aim TX",
                "%.2f",
                r.turret.getFilteredAimTx()
        );

        telemetry.addData(
                "Aim Deadzone",
                r.turret.isAimInDeadzone()
                        ? "INSIDE" : "OUTSIDE"
        );

        // =====================================================
        // APRILTAG DETAILS
        // =====================================================

        telemetry.addLine("========== SELECTED APRILTAG DETAILS ==========");

        r.limelight.addTagTelemetry(telemetry);
        r.limelight.addPoseTelemetry(telemetry);
        r.limelight.addRegressionTelemetry(telemetry);

        // =====================================================
        // CONTROLS
        // =====================================================

        telemetry.addLine("========== ROBOT CONTROLS ==========");

        telemetry.addData(
                "Drive",
                "Left Stick = Move | Right Stick = Turn"
        );

        telemetry.addData(
                "RPM Fine",
                "D-pad Left/Right = -5/+5 RPM"
        );

        telemetry.addData(
                "RPM Coarse",
                "D-pad Up/Down = +/-100 RPM"
        );

        telemetry.addData(
                "Intake",
                "A = On | B = Off | Y = Reverse"
        );

        telemetry.addData(
                "Kickup",
                "HOLD Right Trigger = Shoot | Release = Preload"
        );

        telemetry.addData(
                "Gamepad 2",
                "Y = RPM Up | A = RPM Down | B = Stop Flywheel"
        );

        telemetry.update();
    }
}
