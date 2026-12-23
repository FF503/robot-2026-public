package org.frogforce503.robot2026.subsystems.hood;


public class HoodConstants {

    public static final double kTolerance = 0.5; //Hood position has to be extremely accurate for consistent shot

    public static double START_ANGLE = 2; 
    public static double CLOSE_RANGE_ANGLE = 0;
    public static double CLOSE_TO_HUB_ANGLE = 0;
    public static double NEUTRAL_LOB_ANGLE = 17;
    public static double OPPOSING_LOB_ANGLE = 19;
    public static double TRENCH_ANGLE = 7; //25
    public static double TOWER_ANGLE = 9;
    public static double DEPOT_ANGLE = 11;

    public static double TRENCH_AUTON_SHOT_ANGLE = 0.75;

    //camera integration for rest of angles

    public static final double kLoopPeriodSecs = 0.02;
    
}
