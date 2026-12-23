package org.frogforce503.robot2026.subsystems.indexer.io;
import org.littletonrobotics.junction.AutoLog;

import com.revrobotics.spark.ClosedLoopSlot;
import org.frogforce503.lib.motorcontrol.FFConfig;


public interface IndexerIO {
    @AutoLog
    class IndexerIOInputs {
        public IndexerIOData data = new IndexerIOData(
            false, 
            0.0, 
            0.0, 
            0.0, 
            0.0);
    }

    record IndexerIOData(
        boolean motorConnected,
        double velocity,
        double appliedVolts,
        double CurrentAmps,
        double tempCelsius) {}

    public default void updateInputs(IndexerIOInputs inputs) {}

    public default void runPercentOutput(double percentOutput) {}
 
    public default void runVolts(double volts) {}

    public default void runVelocity(double velocity) {}

    public default void stop() {}

    public default void setPID(double kP, double kI, double kD, ClosedLoopSlot slot) {}

    public default void setBrakeMode(boolean enabled) {}

    public default void setFeedForward(FFConfig feedforward, int slot) {}
}