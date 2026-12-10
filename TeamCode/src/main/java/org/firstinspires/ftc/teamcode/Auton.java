package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.Robot;

@Autonomous(name = "Auton")
public class Auton extends LinearOpMode {

    private static final double POLLEN_RPM = 3150;

    private static final double RPM_TOLERANCE = 50;
    private static final double SPINUP_TIMEOUT_S = 4.0;

    private static final double FIRST_SHOT_S = 1.0;
    private static final double WALL_OPEN_WAIT_S = 3.0;
    private static final double SECOND_SHOT_S = 1.0;

    private Robot r;
    private String stage = "";

    private ElapsedTime runtime = new ElapsedTime();

    @Override
    public void runOpMode() {

        r = new Robot(hardwareMap);

        r.drivetrain.drive(0, 0, 0, 0);

        telemetry.addData("Status", "Ready");
        telemetry.update();

        r.lift.up();

        waitForStart();

        if (!opModeIsActive()) return;

        // Spin up Pollen flywheel
//        r.intake.on();
//        r.flywheel.setTargetRPM(POLLEN_RPM);
//        r.kickup.push();
        r.lift.down();

        waitForFlywheels();

//        // First batch
//        stage = "Shooting first balls";
//        kick(FIRST_SHOT_S);
//
//        // Open wall
//
//        // Recover flywheel speed
//        stage = "Recovering RPM";
//        waitForFlywheels();
//
//        // Second batch
//        stage = "Shooting more";
//        kick(SECOND_SHOT_S);
//
//        // Stop flywheel
//        stage = "Done";
//        r.flywheel.stop();
//        hold(0.3);

        // left
        r.drivetrain.drive(-0.5, 0, 0, 0);
        runtime.reset();
        while (opModeIsActive() && runtime.seconds() < 0.5) {
            idle();
        }
        r.drivetrain.drive(0, 0, 0, 0);

//        // left
//        r.drivetrain.drive(0, 0.5, 0, 0);
//        runtime.reset();
//        while (opModeIsActive() && runtime.seconds() < 1.5) {
//            idle();
//        }
//        r.drivetrain.drive(0, 0, 0, 0);
//
//        // forward
//        r.drivetrain.drive(0.5, 0, 0, 0);
//        runtime.reset();
//        while (opModeIsActive() && runtime.seconds() < 3) {
//            idle();
//        }
//        r.drivetrain.drive(0, 0, 0, 0);
//
//
//        // slam into robot
//        r.drivetrain.drive(0, 0.25, 0, 0);
//        runtime.reset();
//        while (opModeIsActive() && runtime.seconds() < 1) {
//            idle();
//        }
//        r.drivetrain.drive(0, 0, 0, 0);
//
//
//        // recover
//        r.drivetrain.drive(0, -0.25, 0, 0);
//        runtime.reset();
//        while (opModeIsActive() && runtime.seconds() < 1) {
//            idle();
//        }
//        r.drivetrain.drive(0, 0, 0, 0);
//
//        // forward
//        r.drivetrain.drive(0.5, 0, 0, 0);
//        runtime.reset();
//        while (opModeIsActive() && runtime.seconds() < .75) {
//            idle();
//        }
//        r.drivetrain.drive(0, 0, 0, 0);
//
//        // back into park
//        r.drivetrain.drive(0, .5, 0, 0);
//        runtime.reset();
//        while (opModeIsActive() && runtime.seconds() < 0.25) {
//            idle();
//        }
        r.drivetrain.drive(0, 0, 0, 0);


    }

    private void hold(double seconds) {
        ElapsedTime t = new ElapsedTime();

        while (opModeIsActive() && t.seconds() < seconds) {
            loopOnce();
        }
    }

    private void kick(double seconds) {
        ElapsedTime t = new ElapsedTime();

        while (opModeIsActive() && t.seconds() < seconds) {
            r.kickup.shoot();
            loopOnce();
        }

        r.kickup.stop();
    }

    private void waitForFlywheels() {
        ElapsedTime t = new ElapsedTime();

        while (opModeIsActive()
                && t.seconds() < SPINUP_TIMEOUT_S
                && !flywheelsAtSpeed()) {

            loopOnce();
        }
    }

    private boolean flywheelsAtSpeed() {
        return Math.abs(r.flywheel.getRPM() - POLLEN_RPM)
                < RPM_TOLERANCE;
    }

    private void loopOnce() {

        r.turret.update();
        r.flywheel.update();


        telemetry.addData("Stage", stage);

        telemetry.addData("Pollen RPM", "%.0f / %.0f",
                r.flywheel.getRPM(),
                r.flywheel.getTargetRPM());

        telemetry.update();

        sleep(10);
    }
}