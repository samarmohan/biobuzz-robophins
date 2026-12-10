package org.firstinspires.ftc.teamcode.utils;

public class TeleOpConstants {

    // ---------------------------------------------------------------------------------------
    // FLYWHEEL PID (error is in RPM)
    // ---------------------------------------------------------------------------------------
    public static final double POLLEN_FLYWHEEL_KP = 0.1;
    public static final double POLLEN_FLYWHEEL_KI = 0.0;
    public static final double POLLEN_FLYWHEEL_KD = 0.0;
    public static final double POLLEN_FLYWHEEL_KF = 0.75;
    public static final double POLLEN_FLYWHEEL_DEADZONE = 0.0;

    // ---------------------------------------------------------------------------------------
    // FLYWHEEL SETTINGS
    // ---------------------------------------------------------------------------------------
    public static final double FLYWHEEL_TICKS_PER_REV = 28.0;
    public static final double MAX_FLYWHEEL_RPM = 6000.0;
    public static final double DEFAULT_FLYWHEEL_RPM = 3050;

    public static final double RPM_INCREMENT = 100.0;         // dpad up/down
    public static final double FINE_RPM_INCREMENT = 5.0;      // dpad left/right

    public static final double FLYWHEEL_MAX_POWER = 1.0;
    public static final double FLYWHEEL_MIN_RUNNING_POWER = 0.25;            // floor while still below the target
    public static final double FLYWHEEL_TARGET_RAMP_RPM_PER_SEC = 1200.0;    // how fast the target eases up/down

    // Startup: fixed power until the wheel is clearly turning
    public static final double FLYWHEEL_STARTUP_POWER = 0.35;
    public static final double FLYWHEEL_STARTUP_MIN_TIME = 0.75;
    public static final double FLYWHEEL_STARTUP_MIN_RPM = 150.0;
    public static final double FLYWHEEL_STARTUP_TIMEOUT = 4.0;

    // Encoder watchdog: no encoder movement for this long means something is wrong
    public static final double FLYWHEEL_NO_MOTION_TIMEOUT = 2.0;
    public static final double FLYWHEEL_HIGH_POWER_THRESHOLD = 0.28;   // at/above this power = fault, below = just stop

    // ---------------------------------------------------------------------------------------
    // TURRET AIM
    // The aim PID works on tx / AIM_TX_SCALE_DEGREES, so AIM_KP is "power per 10 degrees of tx".
    // ---------------------------------------------------------------------------------------
    public static final double AIM_KP = 0.4;
    public static final double AIM_KI = 0.0;
    public static final double AIM_KD = 0.0;
    public static final double AIM_KF = 0.0;

    public static final double AIM_SIGN = 1.0;                // -1.0 if auto aim turns away from the target
    public static final double AIM_DEADZONE = 3.0;            // stop turning once |tx| is below this...
    public static final double AIM_DEADZONE_EXIT = 4.0;       // ...and start again when it grows past this
    public static final double AIM_TX_FILTER_ALPHA = 0.30;    // tx smoothing (1.0 = no smoothing)
    public static final double AIM_TX_SCALE_DEGREES = 10.0;
    public static final double AIM_AUTO_MAX_POWER = 0.35;

    public static final double MANUAL_ROTATION_MAX_POWER = 0.5;   // full right stick = this much power

    // ---------------------------------------------------------------------------------------
    // LIMELIGHT
    // ---------------------------------------------------------------------------------------
    public static final int BLUE_PIPELINE = 1;
    public static final int RED_PIPELINE = 0;

    // Each hive has two groups of HIVE_GROUP_SIZE tags: FIRST..FIRST+3 and FIRST+4..FIRST+7.
    public static final int HIVE_GROUP_SIZE = 4;
    public static final int BLUE_HIVE_FIRST_TAG = -1;   // blue groups: 38-41 and 42-45
    public static final int RED_HIVE_FIRST_TAG = -1;    // TODO: first tag ID of the red hive. -1 = no ID filter (uses every tag the red pipeline returns)

    public static final double AREA_SAMPLE_INTERVAL_S = 0.5;   // average area refreshes at 2 Hz
    public static final double AREA_PERCENT_SCALE = 100.0;

    // ---------------------------------------------------------------------------------------
    // CONTROLS
    // ---------------------------------------------------------------------------------------
    public static final double TRIGGER_THRESHOLD = 0.5;
}