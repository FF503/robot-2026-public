package org.frogforce503.robot2026.hardware.subsystemhardware;

import org.frogforce503.lib.motorcontrol.FFConfig;
import org.frogforce503.lib.motorcontrol.PIDConfig;

public record IntakeHardware(
    /* ------------------------------ Pivot Configuration ------------------------------ */
    int pivotID,

    boolean pivotMotorInverted,
    boolean pivotAbsoluteEncoderInverted,
    double pivotMechanismRatio,
    double pivotZeroOffset,
    int pivotCurrentLimit,

    double pivotMinAngle, double pivotMaxAngle, // Radians
    double pivotMaxVelocity, double pivotMaxAcceleration, // Radians per second and radians per second squared for profile

    PIDConfig pivotSlot0Config,
    PIDConfig pivotSlot1Config,
    PIDConfig pivotSlot2Config,
    PIDConfig pivotSlot3Config,

    FFConfig feedForwardConfig, // Feedforward Gains 
    
   
    /* ------------------------------Roller Configuration ------------------------------ */
    int rollerLeaderID,
    int rollerFollowerID,

    boolean rollerLeaderInverted,
    boolean rollerFollowerInverted,

    double rollerMechanismRatio,
    int rollerCurrentLimit,

    double rollerMaxDeceleration, double rollerMaxAcceleration, // Radians per second

    PIDConfig rollerSlot0Config,
    PIDConfig rollerSlot1Config,
    PIDConfig rollerSlot2Config,
    PIDConfig rollerSlot3Config,

    double kV
) {}