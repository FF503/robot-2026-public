package org.frogforce503.robot2026.subsystems.intake;
import edu.wpi.first.math.util.Units;

public class IntakeConstants {
    public static final double PIVOT_POSITION_TOLERANCE = 3.0;
    public static final double ROLLER_VELOCITY_TOLERANCE = 75;
    public static final double PIVOT_VOLTAGE_DOWN = 0.5;

    public static final double PIVOT_PUSH_WAIT_TIME = 1.2;
    public static final double PIVOT_PUSH_TIME_DIFFERENCE = 0.7;
    public static final double PIVOT_AGITATE_TIME_DIFFERENCE = 0.6;

    // Pivot Goals
    public static final double PIVOT_INTAKE = -10.0;
    public static final double PIVOT_IDLE = 0.0;
    public static final double PIVOT_STOW = 70.0; //95 previously

    public static final double PIVOT_PUSH_STEP_ONE = 40;
    public static final double PIVOT_PUSH_STEP_TWO = 70;
    public static final double PIVOT_PUSH_STEP_THREE = 100;

    public static final double PIVOT_AGITATE_UP = 60;
    public static final double PIVOT_AGITATE_DOWN = 45;

    // Roller Goals
    public static final double ROLLER_ZERO = 0;
    public static final double ROLLER_VELOCITY = 5000;
    public static final double ROLLER_VELOCITY_AUTON = 6000;
    public static final double ROLLER_REVERSE_VELOCITY = -2500;
    public static final double ROLLER_IDLE = 1000;
}
