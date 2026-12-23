package org.frogforce503.robot2026.hardware.subsystemhardware;

import org.frogforce503.lib.motorcontrol.FFConfig;
import org.frogforce503.lib.motorcontrol.PIDConfig;

public record HoodHardware(
    int id,

    boolean motorInverted,
    boolean absoluteEncoderInverted,
    double mechanismRatio,
    double zeroOffset,
    int currentLimit,
   
    double maxVelocity, 
    double maxAcceleration, // Radians per second and radians per second squared

    PIDConfig slot0Config,
    PIDConfig slot1Config,
    PIDConfig slot2Config,
    PIDConfig slot3Config,
    
    FFConfig ffConfig,

    double minAngle, double maxAngle,
    double robotToHoodZeroOffset
) {}
