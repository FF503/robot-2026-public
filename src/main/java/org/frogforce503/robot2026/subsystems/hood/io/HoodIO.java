package org.frogforce503.robot2026.subsystems.hood.io;

import org.frogforce503.lib.motorcontrol.FFConfig;
import org.littletonrobotics.junction.AutoLog;

import com.revrobotics.spark.ClosedLoopSlot;

public interface HoodIO {
    @AutoLog
    
    class HoodIOInputs{
        public HoodIOData data = new HoodIOData(
            false,
            0, 
            0, 
            0, 
            0, 
            0
        );
    }

    record HoodIOData(
        boolean isConnected,
        double position,
        double velocity, 
        double appliedVolts,
        double currentAmps,
        double tempCelsius){}

    public default void updateInputs(HoodIOInputs inputs) {}

    public default void reset() {}

    public default void runPercentOutput(double percentOutput) {}

    public default void runVoltage(double voltage) {} //not sure if needed

    public default void runPosition(double position) {}
    
    public default void runPosition(double position, ClosedLoopSlot slot) {}

    public default void stop() {}

    public default void setPID(double kP, double kI, double kD, ClosedLoopSlot slot) {}

    public default void setFeedForward(FFConfig ffConfig, ClosedLoopSlot slot) {}

    public default void setPIDSlot(ClosedLoopSlot slot) {}

    public default void setBrakeMode(boolean brake) {}
    
}

