package org.frogforce503.robot2026.subsystems.climber;

public final class ClimberConstants {
  //Hook Constants

    // Constraints
    public static final double HOOK_TOLERANCE = 0.25; // Inches
    public static final double HOOK_LIMIT_SWITCH_DEBOUNCE_TIME = 0.1;
    public static final double HOOK_MAX_JOYSTICK_POWER = 0.85;

    // Goals
    public static final double HOOK_ZERO_POWER = 0;
    public static final double HOOK_UP_POWER = 0.25; 
    public static final double HOOK_DOWN_POWER = -0.25;
    public static final double HOOK_UNCLIMB_POWER = -0.5;

    public static final double HOOK_RAISE_HEIGHT = 13.4; // Inches
    public static final double HOOK_CLIMB_HEIGHT = 10.4;
    public static final double HOOK_ZERO_HEIGHT = 0;
}