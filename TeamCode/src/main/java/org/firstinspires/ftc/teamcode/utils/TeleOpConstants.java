
package org.firstinspires.ftc.teamcode.utils;

public class TeleOpConstants {

    // Pollen flywheel - Custom PIDF
    public static final double POLLEN_FLYWHEEL_KP = 0.00017;
    public static final double POLLEN_FLYWHEEL_KI = 0.0;
    public static final double POLLEN_FLYWHEEL_KD = 0.0;

    public static final double POLLEN_FLYWHEEL_KS = 0.19;
    public static final double POLLEN_FLYWHEEL_KV = 0.0001885;

    public static final double POLLEN_FLYWHEEL_DEADZONE = 0.0;
    // Nectar flywheel
    public static final double NECTAR_FLYWHEEL_KP = 0.001;
    public static final double NECTAR_FLYWHEEL_KI = 0.0;
    public static final double NECTAR_FLYWHEEL_KD = 0.0;
    public static final double NECTAR_FLYWHEEL_KF = 0.0;
    public static final double NECTAR_FLYWHEEL_DEADZONE = 0.0;

    // Flywheel encoder and limits
    public static final double FLYWHEEL_TICKS_PER_REV = 28.0;
    public static final double MAX_FLYWHEEL_RPM = 6000.0;

    // THIS WAS MISSING
    public static final double RPM_INCREMENT = 100.0;

    // Flywheel safety
    public static final double FLYWHEEL_MAX_POWER = 1.0;
    public static final double FLYWHEEL_POWER_RAMP_PER_SEC = 1.5;
    public static final double FLYWHEEL_ENCODER_NO_MOTION_TIMEOUT_SEC = 0.75;

    // Pitch
    public static final double PITCH_MIN = 0.0;
    public static final double PITCH_MAX = 1.0;
    public static final double PITCH_START = 0.5;
    public static final double PITCH_SPEED = 1.0;

    // Controls
    public static final double STICK_DEADBAND = 0.05;

    // Autoaim PID
    public static final double AIM_KP = 0.04;
    public static final double AIM_KI = 0.0;
    public static final double AIM_KD = 0.0;
    public static final double AIM_KF = 0.05;
    public static final double AIM_DEADZONE = 2.0;
}
