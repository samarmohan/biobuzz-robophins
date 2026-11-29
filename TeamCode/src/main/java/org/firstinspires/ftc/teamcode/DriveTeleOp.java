
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.robot.Robot;

import static org.firstinspires.ftc.teamcode.utils.TeleOpConstants.*;

@TeleOp(name = "DriveTeleOpUpdated")
public class DriveTeleOp extends OpMode {

    private Robot r;

    public Gamepad currentGamepad1 = new Gamepad();
    public Gamepad currentGamepad2 = new Gamepad();

    public Gamepad previousGamepad1 = new Gamepad();
    public Gamepad previousGamepad2 = new Gamepad();

    private boolean kickupOn = false;

    @Override
    public void init() {

        r = new Robot(hardwareMap);

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        // Initial flywheel RPM
        r.turret.setTargetRPM(0.0);
    }

    @Override
    public void start() {

        telemetry.setMsTransmissionInterval(10);

        r.drivetrain.resetFieldCentric();

        r.limelight.start();
        r.limelight.setPipeline(1);
    }

    @Override
    public void stop() {

        r.limelight.stop();

        r.turret.stopFlywheel();
        r.turret.stopRotation();
        r.turret.holdSpin();
        r.turret.update();

        r.kickup.stop();
        r.intake.off();

        kickupOn = false;
    }

    @Override
    public void loop() {

        // Save previous gamepad states
        previousGamepad1.copy(currentGamepad1);
        previousGamepad2.copy(currentGamepad2);

        // Read current gamepad states
        currentGamepad1.copy(gamepad1);
        currentGamepad2.copy(gamepad2);

        drive();
        aim();
        turret();
        intake();
        shoot();
        telemetry();
    }

    // -------------------------
    // Drivetrain
    // -------------------------

    public void drive() {

        double y = -currentGamepad1.left_stick_y;
        double x = currentGamepad1.left_stick_x;
        double rx = currentGamepad1.right_stick_x;

        // D-pad strafe overrides left stick X
        if (currentGamepad1.dpad_left) {

            x = -1.0;

        } else if (currentGamepad1.dpad_right) {

            x = 1.0;
        }

        r.drivetrain.drive(
                y,
                -x,
                -rx,
                0
        );

        // Reset field-centric orientation
        if (currentGamepad1.options &&
                !previousGamepad1.options) {

            r.drivetrain.resetFieldCentric();
        }
    }

    // -------------------------
    // Intake
    // -------------------------

    public void intake() {

        if (currentGamepad1.a) {

            r.intake.on();

        } else if (currentGamepad1.b) {

            r.intake.off();

        } else if (currentGamepad1.y) {

            r.intake.out();
        }
    }

    // -------------------------
    // Kickup
    // -------------------------

    public void shoot() {

        // Toggle kickup on a new trigger press
        if (currentGamepad1.right_trigger > 0.5 &&
                previousGamepad1.right_trigger <= 0.5) {

            kickupOn = !kickupOn;

            if (kickupOn) {

                r.kickup.shoot();

            } else {

                r.kickup.stop();
            }
        }
    }

    // -------------------------
    // Limelight Autoaim
    // -------------------------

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

    // -------------------------
    // Turret / Flywheel
    // -------------------------

    public void turret() {

        // Gamepad 1: Increase RPM
        if (currentGamepad1.dpad_up &&
                !previousGamepad1.dpad_up) {

            r.turret.adjustTargetRPM(RPM_INCREMENT);
        }

        // Gamepad 1: Decrease RPM
        if (currentGamepad1.dpad_down &&
                !previousGamepad1.dpad_down) {

            r.turret.adjustTargetRPM(-RPM_INCREMENT);
        }

        // Gamepad 2: Increase RPM
        if (currentGamepad2.y &&
                !previousGamepad2.y) {

            r.turret.adjustTargetRPM(RPM_INCREMENT);
        }

        // Gamepad 2: Decrease RPM
        if (currentGamepad2.a &&
                !previousGamepad2.a) {

            r.turret.adjustTargetRPM(-RPM_INCREMENT);
        }

        // Gamepad 2: Stop flywheel
        if (currentGamepad2.b &&
                !previousGamepad2.b) {

            r.turret.stopFlywheel();
        }

        // Update turret and flywheel exactly once per loop
        r.turret.update();
    }

    // -------------------------
    // Telemetry
    // -------------------------

    public void telemetry() {

        telemetry.addLine("========== AUTO AIM ==========");

        telemetry.addData(
                "AutoAim",
                currentGamepad1.left_trigger > 0.5
                        ? "ACTIVE" : "INACTIVE"
        );

        telemetry.addData(
                "Result Valid",
                r.limelight.isResultValid()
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
                "Pipeline TA",
                "%.2f",
                r.limelight.getPipelineTa()
        );

        telemetry.addData(
                "Turret Spin Power",
                "%.3f",
                r.turret.getSpinPower()
        );

        telemetry.addLine("========== FLYWHEEL SYSTEM ==========");

        telemetry.addData(
                "Kickup",
                kickupOn ? "ON" : "OFF"
        );

        telemetry.addData(
                "Flywheel Target RPM",
                "%.0f",
                r.turret.getTargetRPM()
        );

        telemetry.addData(
                "Flywheel Actual RPM",
                "%.0f",
                r.turret.getRPM()
        );

        telemetry.addData(
                "Flywheel Power",
                "%.3f",
                r.turret.getPower()
        );

        // Correct method name from Turret.java
        telemetry.addData(
                "Raw Encoder Velocity",
                "%.2f",
                r.turret.getRawEncoderVelocity()
        );

        telemetry.addData(
                "Encoder Position",
                r.turret.getEncoderPosition()
        );

        telemetry.addData(
                "Encoder Fault",
                r.turret.hasFlywheelEncoderFault()
                        ? "FAULT"
                        : "NONE"
        );

        telemetry.addData(
                "Fault Details",
                r.turret.getFlywheelFaultMessage()
        );

        telemetry.addLine("========== LIMELIGHT TAGS ==========");

        telemetry.addData(
                "Blue Hive Tags Detected",
                r.limelight.getDetectedTagCount()
        );

        telemetry.addData(
                "Combined Blue Hive TX",
                "%.2f",
                r.limelight.getCombinedBlueHiveTx()
        );

        // Display every currently detected recognized tag
        r.limelight.addTagTelemetry(telemetry);

        r.limelight.addPoseTelemetry(telemetry);

        r.limelight.addRegressionTelemetry(telemetry);

        telemetry.addLine("========== LIMELIGHT DEBUG ==========");

        telemetry.addData(
                "LL Debug",
                r.limelight.debug()
        );

        telemetry.addLine("========== ROBOT CONTROLS ==========");

        telemetry.addData(
                "Field Centric",
                "OPTIONS = Reset"
        );

        telemetry.addData(
                "Intake",
                "A = On | B = Off | Y = Reverse"
        );

        telemetry.addData(
                "Kickup",
                "Right Trigger = Toggle"
        );

        telemetry.addData(
                "Flywheel",
                "D-pad Up/Down = RPM"
        );

        telemetry.addData(
                "Gamepad 2",
                "Y = RPM Up | A = RPM Down | B = Stop"
        );

        telemetry.update();
    }
}
