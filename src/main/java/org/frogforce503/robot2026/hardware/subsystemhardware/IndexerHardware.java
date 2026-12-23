package org.frogforce503.robot2026.hardware.subsystemhardware;
import org.frogforce503.lib.motorcontrol.PIDConfig;
import org.frogforce503.lib.motorcontrol.FFConfig;

public record IndexerHardware(
    int Id,

    int CANRangeId,
    double fovX,
    double fovY,
    int minSignalStrength,
    double proximityThreshold,

    boolean inverted,

    double mechanismRatio,
    
    double offset,

    int currentLimit,

    double maxAcceleration,
    double maxDeceleration,
    
    
    PIDConfig Slot0Config,
    PIDConfig Slot1Config,
    PIDConfig Slot2Config,
    PIDConfig Slot3Config,
    
    FFConfig feedforward
    

){}