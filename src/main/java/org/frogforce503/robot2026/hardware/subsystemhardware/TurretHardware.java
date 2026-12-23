package org.frogforce503.robot2026.hardware.subsystemhardware;

import org.frogforce503.lib.motorcontrol.PIDConfig;
import org.frogforce503.lib.motorcontrol.FFConfig;

import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.trajectory.TrapezoidProfile;

/**
 * @param id CAN ID of the turret motor controller
 * @param motorInverted Whether the turret motor is inverted
 * @param mechanismRatio Ratio between motor rotations and turret rotations
 * @param robotToTurretBaseOffset Transform from robot center to turret center
 * @param robotToTurretZeroOffset Angle in radians from the robot's zero (forward facing) to the turret's physical zero
 * @param absoluteEncoderInverted Whether the absolute encoder is inverted
 * @param absoluteEncoderZeroOffset Offset to apply to the turret position to make it zeroed correctly
 * @param currentLimit Current limit for the turret motor
 * @param negativeRotationRange Rotation range clockwise from the turret's physical zero, negative and could be less than -360 degrees
 * @param positiveRotationRange Rotation range counterclockwise from the turret's physical zero, positive and could be more than 360 degrees
 * @param profileConstraints Contains the max velocity and max acceleration in rads/s and rads/s^2, respectively
 * @param slot0PIDConfig PID values for closed loop slot 0 on the SparkMax
 * @param slot1PIDConfig PID values for closed loop slot 1 on the SparkMax
 * @param slot2PIDConfig PID values for closed loop slot 2 on the SparkMax
 * @param slot3PIDConfig PID values for closed loop slot 3 on the SparkMax
 * @param feedForwardConfig FeedForward values for the simple motor feedforward in Turret.java
 */
public record TurretHardware(
    int id, 

    boolean motorInverted,
    double mechanismRatio,
    Transform3d robotToTurretBaseOffset,
    double robotToTurretZeroOffset,


    boolean absoluteEncoderInverted,
    double absoluteEncoderZeroOffset,
    int currentLimit,

    double negativeRotationRange, double positiveRotationRange, // Radians
    TrapezoidProfile.Constraints profileConstraints, // Max Vel and Max Accel in radians per second and radians per second squared, respectively
    
    PIDConfig slot0PIDConfig, // Slot 0 PID config for position control
    PIDConfig slot1PIDConfig, // Slot 1 PID config for position control
    PIDConfig slot2PIDConfig, // Slot 2 PID config for position control
    PIDConfig slot3PIDConfig, // Slot 3 PID config for position control 

    FFConfig feedForwardConfig // Feedforward config for velocity control
) {}
