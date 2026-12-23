package org.frogforce503.lib.logging;

import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;

/**
 * This class manages an override for motor idle mode (brake/coast) that can be toggled from the dashboard.
 * It tracks both the actual motor state and the dashboard override.
 */
public class LoggedIdleModeOverride {
    boolean motorInCoastMode;
    LoggedNetworkBoolean coastModeOverride;

    public LoggedIdleModeOverride(String dashboardKey, boolean initiallyInCoastMode) {
        coastModeOverride = new LoggedNetworkBoolean("/Tuning/" + dashboardKey + "/Enable Coast Mode");
        motorInCoastMode = initiallyInCoastMode;
    }

    /**
     * Returns whether the motor is currently in coast mode according to the last update
     * @return true if the motor is currently in coast mode
    */
    public boolean isMotorInCoastMode() {
        return motorInCoastMode;
    }

    /**
     * Returns the value of dashboard override for coast mode
     * @return true if the dashboard override is true meaning the motor should be in coast mode
    */
    public boolean coastModeOverrideValue() {
        return coastModeOverride.get();
    }

    /**
     * Call this method to update the current motor idle mode. This should be called whenever the robot code changes the motor's idle mode.
    */
    public void updateIdleMode(boolean inCoastMode) {
        motorInCoastMode = inCoastMode;
        coastModeOverride.set(inCoastMode);
    }

    /**
     * The motor should only be coasted when the dashboard override is true and the motor is currently in brake mode.
     * This is important because changing a motor's config is expensive and can cause CAN bus issues if done too frequently.
     * @return true if the motor should be in coast mode
    */
    public boolean shouldMotorCoast() {
        return coastModeOverride.get() && !motorInCoastMode; 
    }

    /**
     * The motor should only be in braked when the dashboard override is false and the motor is currently in coast mode.
     * This is important because changing a motor's config is expensive and can cause CAN bus issues if done too frequently.
     * @return true if the motor should be in brake mode
    */
    public boolean shouldMotorBrake() {
        return !coastModeOverride.get() && motorInCoastMode; 
    }


}