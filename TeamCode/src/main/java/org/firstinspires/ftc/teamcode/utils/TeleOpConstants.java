
package org.firstinspires.ftc.teamcode.utils;

public class TeleOpConstants {

    // =========================
    // Pollen flywheel PID
    // =========================

    public static final double POLLEN_FLYWHEEL_KP = 0.00022;
    public static final double POLLEN_FLYWHEEL_KI = 0.00002;
    public static final double POLLEN_FLYWHEEL_KD = 0.0;
    public static final double POLLEN_FLYWHEEL_KF = 0.0;

    // Feedforward
    public static final double POLLEN_FLYWHEEL_KS = 0.15;
    public static final double POLLEN_FLYWHEEL_KV = 0.0001885;

    public static final double POLLEN_FLYWHEEL_DEADZONE = 0.0;

    // =========================
    // Nectar flywheel
    // =========================

    public static final double NECTAR_FLYWHEEL_KP = 0.001;
    public static final double NECTAR_FLYWHEEL_KI = 0.0;
    public static final double NECTAR_FLYWHEEL_KD = 0.0;
    public static final double NECTAR_FLYWHEEL_KF = 0.0;
    public static final double NECTAR_FLYWHEEL_DEADZONE = 0.0;

    // =========================
    // Flywheel configuration
    // =========================

    public static final double FLYWHEEL_TICKS_PER_REV = 28.0;

    public static final double MAX_FLYWHEEL_RPM = 6000.0;

    public static final double DEFAULT_FLYWHEEL_RPM = 3280.0;

    public static final double RPM_INCREMENT = 100.0;
    public static final double FINE_RPM_INCREMENT = 5.0;

    // =========================
    // Flywheel startup
    // =========================

    public static final double FLYWHEEL_STARTUP_POWER = 0.35;

    public static final double FLYWHEEL_STARTUP_MIN_TIME = 0.75;
    public static final double FLYWHEEL_STARTUP_MIN_RPM = 150.0;
    public static final double FLYWHEEL_STARTUP_TIMEOUT = 4.0;

    public static final double FLYWHEEL_NO_MOTION_TIMEOUT = 2.0;

    public static final double FLYWHEEL_HIGH_POWER_THRESHOLD = 0.28;

    // =========================
    // Flywheel control
    // =========================

    public static final double FLYWHEEL_MAX_POWER = 1.0;

    public static final double FLYWHEEL_TARGET_RAMP_RPM_PER_SEC = 1200.0;

    public static final double FLYWHEEL_MIN_RUNNING_POWER = 0.25;

    // =========================
    // Pitch
    // =========================

    public static final double PITCH_MIN = 0.0;
    public static final double PITCH_MAX = 1.0;
    public static final double PITCH_START = 0.5;

    public static final double PITCH_SPEED = 1.0;

    // =========================
    // Controls
    // =========================

    public static final double STICK_DEADBAND = 0.05;

    // =========================
    // Turret autoaim PID
    // =========================

    public static final double AIM_KP = 0.4;
    public static final double AIM_KI = 0.0;
    public static final double AIM_KD = 0.0;
    public static final double AIM_KF = 0.0;

    public static final double AIM_DEADZONE = 3.0;
    public static final double AIM_DEADZONE_EXIT = 4.0;

    public static final double AIM_TX_FILTER_ALPHA = 0.30;
    public static final double AIM_TX_SCALE_DEGREES = 10.0;

    public static final double AIM_AUTO_MAX_POWER = 0.35;
}
