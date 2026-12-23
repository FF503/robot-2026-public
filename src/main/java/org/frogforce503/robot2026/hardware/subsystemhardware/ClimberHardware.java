package org.frogforce503.robot2026.hardware.subsystemhardware;
import org.frogforce503.lib.motorcontrol.FFConfig;
import org.frogforce503.lib.motorcontrol.PIDConfig;

public record ClimberHardware(
    int hookId,
    int hookLimitSwitchId,

    boolean hookInverted, 
    double hookMechanismRatio,
    double hookPulleyRadius,
    double robotToClimberXOffset,
   
    int hookCurrentLimit,
    
    double minHeight, double maxHeight,
     
    double hookMaxVelocity, double hookMaxAcceleration,

    PIDConfig hookSlot0Config,
    PIDConfig hookSlot1Config,
    PIDConfig hookSlot2Config,
    PIDConfig hookSlot3Config,
    FFConfig hookFFConfig
) {
    
}
