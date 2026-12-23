package org.frogforce503.robot2026.hardware.subsystemhardware;

import org.frogforce503.lib.motorcontrol.FFConfig;
import org.frogforce503.lib.motorcontrol.PIDConfig;

import edu.wpi.first.math.geometry.Translation2d;


public record ShooterHardware (

    int leaderId,   //ID'S
    int[] followerIds, //ID'S

    boolean leaderInverted,   //Inversion one false one true to spin same way 
    boolean[] followerInverteds, //Inversion one false one true to spin same way 

    double mechanismRatio,

    int currentLimit,
    double shooterOffset,

    PIDConfig slot0PIDConfig,
    PIDConfig slot1PIDConfig,
    PIDConfig slot2PIDConfig,
    PIDConfig slot3PIDConfig,

    FFConfig ffConfig
) {}