package org.frogforce503.robot2026.hardware.subsystemhardware;

import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.utility.PhoenixPIDController;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;

import edu.wpi.first.math.controller.PIDController;

public record DriveHardware (
    SwerveDrivetrainConstants drivetrainConstants,
    SwerveModuleConstants<?,?,?> frontLeft,
    SwerveModuleConstants<?,?,?> frontRight,
    SwerveModuleConstants<?,?,?> backLeft,
    SwerveModuleConstants<?,?,?> backRight,
    PhoenixPIDController aimingController,

    double maxSpeed,
    double maxRotSpeed,

    double maxForwardAccel,
    double maxSkidAccel,
    double maxRotAccel,
    double maxAutonAccel,

    double wheelRadius,
    double driveBaseRadius,
    double driveWidth,

    double slipCurrent,

    double joystickDeadband,

    double driveGearRatio,

    double mass,
    double MOI,
    double wheelCOF,
    PIDController stabilizationController,

    PPHolonomicDriveController pathFollower
){}
