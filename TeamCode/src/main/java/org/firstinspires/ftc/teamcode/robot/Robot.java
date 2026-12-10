package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

public class Robot {

    public Drivetrain drivetrain;
    public Intake intake;
    public Lift lift;
    public Kickup kickup;
    public Flywheel flywheel;
    public Turret turret;
    public Limelight limelight;

    private final HardwareMap hardwareMap;

    public Robot(HardwareMap hardwareMap) {
        this.hardwareMap = hardwareMap;

        drivetrain = new Drivetrain(hardwareMap);
        intake = new Intake(hardwareMap);
        lift = new Lift(hardwareMap);
        kickup = new Kickup(hardwareMap);
        flywheel = new Flywheel(hardwareMap);
        turret = new Turret(hardwareMap);
        limelight = new Limelight(hardwareMap);
    }

    /** Lowest battery voltage across all hubs (0 if none can be read). */
    public double getBatteryVoltage() {
        double lowest = Double.POSITIVE_INFINITY;

        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            double voltage = sensor.getVoltage();

            if (Double.isFinite(voltage) && voltage > 0) {
                lowest = Math.min(lowest, voltage);
            }
        }

        return Double.isFinite(lowest) ? lowest : 0.0;
    }
}