package org.frogforce503.robot2026.subsystems.climber.climberhookio;
import org.littletonrobotics.junction.AutoLog;

import com.revrobotics.spark.ClosedLoopSlot;


// note: dont't know how many limit switches theya re putting for climber. Could be 1 or 2
public interface ClimberHookIO{
    @AutoLog
     class ClimberHookIOInputs {
        public ClimberHookIOData data = new ClimberHookIOData(
        false, 
        0.0, 
        0.0, 
        0.0, 
        0.0, 
        0.0, 
        false);
    }

    record ClimberHookIOData(
        boolean motorConnected,
        double  position,
        double  velocity,
        double  appliedVolts,
        double  currentAmps,
        double  tempCelsius,
        boolean limitSwitchPressed) {}

    default void updateInputs(ClimberHookIOInputs inputs) {}

    default void runOpenLoop(double output) {}

    default void runVolts(double volts) {}

    default void runPosition(double position) {}

    default void stop() {}

    default void setPID(double kP, double kI, double kD, ClosedLoopSlot slot) {}

    default void setPIDSlot(ClosedLoopSlot slot) {}

    default void setBrakeMode(boolean enabled) {}

    default void setHookFeedForwardKg(double kG, ClosedLoopSlot slot) {}

    default void setHookFeedForwardKs(double kS, ClosedLoopSlot slot) {}

    default void resetEncoder() {}
}
