package org.frogforce503.robot2026.subsystems.indexer;

public class IndexerConstants {
    public static final double kTolerance = 25;

    public static final double ZERO = 0;

    public static final double SLOW_MIX = 500; //indexes at a lower rate

    public static final double CARWASH_INTAKE = 5000; //indexes at a higher rate to intake
    
    public static final double CARWASH_UNJAM = -4200; //indexes at a higher rate to intake

    public static final double FASTLANE_INTAKE = 5200; //indexes usually at 3500

    public static final double FASTLANE_UNJAM = -3500; //indexes at a higher rate to intake

    public static final double MIN_FREE_SPEED = 200; // tune on robot

    public static final double COMPRESSION_CURRENT = 30.0; // amps, tune

    public static final double kLoopPeriodSecs = 0.02; // 20 ms loop period 

    public static final double FASTLANE_DIFFERENTIAL = 1.8; //Amount to multiply the fast lane speed by
    
    public static final double CARWASH_DIFFERENTIAL = 1.4; //Amount to multiply the roller floor speed by

    public static final double MAX_MOTOR_SPEED = 5500;

    public static final double CANRANGE_PROXIMITY_HYSTERESIS = 0.02; //depends on where the place canrange
}
