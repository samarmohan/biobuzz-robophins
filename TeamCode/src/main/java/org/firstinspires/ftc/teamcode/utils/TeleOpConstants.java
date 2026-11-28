package org.firstinspires.ftc.teamcode.utils;

public class TeleOpConstants {

    // Pollen flywheel
    public static final double POLLEN_FLYWHEEL_KP = 0.0017;
    public static final double POLLEN_FLYWHEEL_KI = 0.0;
    public static final double POLLEN_FLYWHEEL_KD = 0.0;
    public static final double POLLEN_FLYWHEEL_KF = 0.0;
    public static final double POLLEN_FLYWHEEL_DEADZONE = 50;

    // Nectar flywheel
    public static final double NECTAR_FLYWHEEL_KP = 0.001;
    public static final double NECTAR_FLYWHEEL_KI = 0.0;
    public static final double NECTAR_FLYWHEEL_KD = 0.0;
    public static final double NECTAR_FLYWHEEL_KF = 0.0;
    public static final double NECTAR_FLYWHEEL_DEADZONE = 0.0;

    public static final double FLYWHEEL_TICKS_PER_REV = 28.0;

    public static final double MAX_FLYWHEEL_RPM = 6000.0;
    public static final double RPM_INCREMENT = 100.0;

    public static final double PITCH_MIN = 0.0;
    public static final double PITCH_MAX = 1.0;
    public static final double PITCH_START = 0.5;

    public static final double PITCH_SPEED = 1;
    public static final double STICK_DEADBAND = 0.05;


    public static final double AIM_KP = 0.04;    // Down from 0.05 (prevents overshooting the 3° deadzone)
    public static final double AIM_KI = 0.0;
    public static final double AIM_KD = 0.0;      // Down from 1.5 (this was causing the violent jitter)
    public static final double AIM_KF = 0.05;     // Down from 0.1 (just barely enough to start moving)
    public static final double AIM_DEADZONE = 3.0;
}