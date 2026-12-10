package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.robot.Robot;

import static org.firstinspires.ftc.teamcode.utils.TeleOpConstants.*;

// FIRST DRIVER
/*
left stick: drive
right stick: turn
options: reset field centric

a: intake on
b: intake stop
y: intake out

hold left trigger: auto aim
hold right trigger: shoot (release = kickup reverse preload)

dpad up/down: rpm +/- 100 (coarse)
x: stop flywheel
 */

// SECOND DRIVER
/*
dpad up: lower intake
dpad down: raise intake

hold left trigger: override auto aim
right stick: turret rotation (while holding the override)

b: set team red
x: set team blue
 */

@TeleOp(name = "DriveTeleOp")
public class DriveTeleOp extends OpMode {

    private Robot r;

    public Gamepad currentGamepad1 = new Gamepad();
    public Gamepad currentGamepad2 = new Gamepad();

    public Gamepad previousGamepad1 = new Gamepad();
    public Gamepad previousGamepad2 = new Gamepad();

    private boolean shooting = false;
    private boolean autoAiming = false;
    private boolean manualOverride = false;

    @Override
    public void init() {
        r = new Robot(hardwareMap);

        r.lift.up(); // intake starts raised (this also powers the lift servo)

        telemetry.addData("Status", "Initialized");
        telemetry.update();
    }

    @Override
    public void start() {
        telemetry.setMsTransmissionInterval(10);

        r.drivetrain.resetFieldCentric();

        r.limelight.setTeam(true); // blue until the second driver says otherwise
        r.limelight.start();

        r.flywheel.setTargetRPM(DEFAULT_FLYWHEEL_RPM);

        r.kickup.push(); // preload: pushes the ball back while we're not shooting
    }

    @Override
    public void stop() {
        r.limelight.stop();

        r.flywheel.stop();
        r.turret.stopRotation();

        r.kickup.stop();
        r.intake.off();
    }

    @Override
    public void loop() {
        previousGamepad1.copy(currentGamepad1);
        previousGamepad2.copy(currentGamepad2);

        currentGamepad1.copy(gamepad1);
        currentGamepad2.copy(gamepad2);

        r.limelight.update();

        drive();
        intake();
        lift();
        shoot();
        team();
        aim();
        flywheel();

        r.flywheel.update();
        r.turret.update();

        telemetry();
    }

    // ---------------------------------------------------------------------------------------
    // Controls
    // ---------------------------------------------------------------------------------------

    public void drive() {
        double y = -currentGamepad1.left_stick_y;
        double x = currentGamepad1.left_stick_x;
        double rx = currentGamepad1.right_stick_x;

        // D-pad is reserved for RPM control
        r.drivetrain.drive(y, -x, -rx, 0);

        if (currentGamepad1.options && !previousGamepad1.options) {
            r.drivetrain.resetFieldCentric();
        }
    }

    public void intake() {
        if (currentGamepad1.a) {
            r.intake.on();
        } else if (currentGamepad1.b) {
            r.intake.off();
        } else if (currentGamepad1.y) {
            r.intake.out();
        }
    }

    // Second driver: dpad up lowers the intake, dpad down raises it
    public void lift() {
        if (currentGamepad2.dpad_up /*&& !previousGamepad2.dpad_up*/) {
            r.lift.up();
        } else if (currentGamepad2.dpad_down /*&& !peviousGamepad2.dpad_down*/) {
            r.lift.lift.setPwmDisable();

        }
    }

    public void shoot() {
        shooting = currentGamepad1.right_trigger > TRIGGER_THRESHOLD;

        if (shooting) {
            r.kickup.shoot();
        } else {
            r.kickup.push();
        }
    }

    // Second driver: B = red, X = blue
    public void team() {
        if (currentGamepad2.b && !previousGamepad2.b) {
            r.limelight.setTeam(false);
        }

        if (currentGamepad2.x && !previousGamepad2.x) {
            r.limelight.setTeam(true);
        }
    }

    // First driver's left trigger auto aims. The second driver's left trigger overrides it,
    // and while it is held the right stick turns the turret.
    public void aim() {
        manualOverride = currentGamepad2.left_trigger > TRIGGER_THRESHOLD;
        boolean wantsAutoAim = currentGamepad1.left_trigger > TRIGGER_THRESHOLD && !manualOverride;

        if (manualOverride) {
            r.turret.manualRotate(currentGamepad2.right_stick_x);
        }

        if (wantsAutoAim) {
            r.turret.autoAim(r.limelight.hasTarget(), r.limelight.getCombinedTx());
        } else if (autoAiming) {
            r.turret.holdSpin(); // auto aim just ended: reset the aim filter and PID
        }

        autoAiming = wantsAutoAim;
    }

    // First driver: dpad changes RPM, X stops the flywheel
    public void flywheel() {
        if (currentGamepad1.dpad_up && !previousGamepad1.dpad_up) {
            r.flywheel.adjustTargetRPM(RPM_INCREMENT);
        }

        if (currentGamepad1.dpad_down && !previousGamepad1.dpad_down) {
            r.flywheel.adjustTargetRPM(-RPM_INCREMENT);
        }


        if (currentGamepad1.x && !previousGamepad1.x) {
            r.flywheel.stop();
        }
    }

    // ---------------------------------------------------------------------------------------
    // Telemetry
    // ---------------------------------------------------------------------------------------

    public void telemetry() {
        addFlywheelTelemetry();
        addAimTelemetry();
        addLimelightTelemetry();
        addMechanismTelemetry();
        addControlsTelemetry();

        telemetry.update();
    }

    private void addFlywheelTelemetry() {
        telemetry.addLine("========== FLYWHEEL ==========");

        telemetry.addData("Status", r.flywheel.getStatus());
        telemetry.addData("TARGET RPM", "%.0f", r.flywheel.getTargetRPM());
        telemetry.addData("RAMPED TARGET RPM", "%.0f", r.flywheel.getRampedTargetRPM());
        telemetry.addData("ACTUAL RPM", "%.0f", r.flywheel.getRPM());
        telemetry.addData("Error (actual - target)", "%.0f", r.flywheel.getRPM() - r.flywheel.getTargetRPM());
        telemetry.addData("POWER", "%.3f", r.flywheel.getPower());
        telemetry.addData("BATTERY", "%.2f V", r.getBatteryVoltage());
        telemetry.addData("Encoder Fault", r.flywheel.hasFault() ? "FAULT" : "NONE");
        telemetry.addData("Fault Details", r.flywheel.getFaultMessage());
    }

    private void addAimTelemetry() {
        telemetry.addLine("========== AIM ==========");

        String mode = manualOverride ? "MANUAL OVERRIDE" : (autoAiming ? "AUTO AIM" : "OFF");

        telemetry.addData("Mode", mode);
        telemetry.addData("Team", r.limelight.isBlueTeam() ? "BLUE" : "RED");
        telemetry.addData("Combined TX", "%.2f degrees", r.limelight.getCombinedTx());
        telemetry.addData("Filtered Aim TX", "%.2f", r.turret.getFilteredAimTx());
        telemetry.addData("Aim Deadzone", r.turret.isAimInDeadzone() ? "INSIDE" : "OUTSIDE");
        telemetry.addData("Turret Spin Power", "%.3f", r.turret.getSpinPower());
        telemetry.addData("Pipeline TX / TY", "%.2f / %.2f",
                r.limelight.getPipelineTx(), r.limelight.getPipelineTy());
    }

    private void addLimelightTelemetry() {
        telemetry.addLine("========== LIMELIGHT ==========");

        telemetry.addData("Debug", r.limelight.debug());
        telemetry.addData("Average Tag Area", "%s (updated %.0f ms ago)",
                r.limelight.getAverageAreaText(), r.limelight.getAreaSampleAgeMs());

        telemetry.addData("Raw Tags", "%d: %s", r.limelight.getRawTagCount(), r.limelight.getRawTagIds());
        telemetry.addData("Raw Tag TX/TY", r.limelight.getRawTagDetails());

        telemetry.addData("Selected Group", r.limelight.getSelectedGroup());
        telemetry.addData("Selected Tags", "%d: %s", r.limelight.getSelectedTagCount(), r.limelight.getSelectedTagIds());
        telemetry.addData("Selected Tag TX/TY", r.limelight.getSelectedTagDetails());
        telemetry.addData("Selected Tag Poses", r.limelight.getSelectedTagPoses());
        telemetry.addData("Average TX / TY", "%.3f / %.3f", r.limelight.getAverageTx(), r.limelight.getAverageTy());
    }

    private void addMechanismTelemetry() {
        telemetry.addLine("========== MECHANISMS ==========");

        telemetry.addData("Kickup Mode", shooting ? "SHOOTING - HELD" : "REVERSE PRELOAD");
        telemetry.addData("Kickup Power", shooting ? r.kickup.getShootPower() : r.kickup.getPreloadPower());
        telemetry.addData("Intake Lift", r.lift.isUp() ? "UP" : "DOWN");
    }

    private void addControlsTelemetry() {
        telemetry.addLine("========== CONTROLS ==========");

        telemetry.addData("Driver 1", "Sticks = drive | A/B/Y = intake on/stop/out | LT = auto aim | RT = shoot");
        telemetry.addData("Driver 1 RPM", "Dpad up/down = +/-100 | left/right = -/+5 | X = stop flywheel");
        telemetry.addData("Driver 2", "Dpad up/down = lower/raise intake | LT + right stick = manual turret | B/X = red/blue");
    }
}