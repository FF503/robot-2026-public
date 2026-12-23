package org.frogforce503.lib.motorcontrol;

import edu.wpi.first.math.controller.PIDController;

/**
 * Record holding gains for a WPILib PIDController, as well as integral zone and integral limits.
 * 
 * @param kP Proportional gain
 * @param kI Integral gain
 * @param kD Derivative gain
 * @param kIZone Integral zone (range around the setpoint where the integral term is active)
 * @param kMinimumIntegral Minimum integral term output (to prevent windup)
 * @param kMaximumIntegral Maximum integral term output (to prevent windup)
 */
public record PIDConfig(
    double kP,
    double kI,
    double kD,
    double kIZone,
    double kMinimumIntegral,
    double kMaximumIntegral
) {
    public PIDConfig(double kP, double kI, double kD, double kIZone) {
        this(kP, kI, kD, kIZone, -1.0, 1.0);
    }

    public PIDConfig(double kP, double kI, double kD) {
        this(kP, kI, kD, Double.POSITIVE_INFINITY);
    }

    public PIDConfig() {
        this(0.0, 0.0, 0.0);
    }

    public PIDController toPIDController() {
        PIDController controller = new PIDController(kP, kI, kD);
        controller.setIZone(kIZone);
        controller.setIntegratorRange(kMinimumIntegral, kMaximumIntegral);
        return controller;
    }
}
