package org.frogforce503.robot2026.subsystems.shooter;

public class ShooterConstants {
   

    // GOALS
    public static final int HIGHSPEED_RPM = 5000; // RPM
    public static final int MEDIUMSPEED_RPM = 3000; // RPM
    public static final int LOWSPEED_RPM = 1500; // RPM
    public static final int ZERO_RPM = 0;  //RPM

    public static final int IDLESPEED_RPM = 1000; // RPM - for keeping flywheel spinning between shots
    public static final int CLOSE_TO_HUB_RPM = 2350;
    public static final int TRENCH_RPM = 2750;
    public static final int DEPOT_RPM = 3000;
    public static final int TOWER_RPM = 2850;
    public static final int NEUTRAL_LOB_RPM = 3000;
    public static final int OPPOSING_LOB_RPM = 4000; //RPM
    public static final int RAMP_UP_RPM = 2200;
    public static final double SHOOTER_TOLERANCE = 100.0; // RPM
    public static final double AT_GOAL_DEBOUNCE_TIME = 0.2;

    public static final int TRENCH_AUTON_SHOT_RPM = 2620;


    // public static final int DEFAULTSPEED_RPM = 4250; // RPM
    
    /*  Other important notes: 
    - TalonFX's have a special configuration for velocity control need to code seperately in the IO system
    - SparkMAX's dont require special configuration as long Control method is set to Velocity for RPM(default is RPM)
    - adjust value if needed based on testing


*/
}