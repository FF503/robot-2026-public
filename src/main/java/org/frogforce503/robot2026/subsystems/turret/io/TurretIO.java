package org.frogforce503.robot2026.subsystems.turret.io;

import org.littletonrobotics.junction.AutoLog;

public interface TurretIO {
    @AutoLog
    public class TurretIOInputs {
        public TurretIOData data = new TurretIOData(false, 0, 0, 0, 0, 0, 0);
    }

    public record TurretIOData (
        boolean connected,    
        double relativePositionRads,
        double absolutePositionRads,
        double velocityRadsPerSec,
        double appliedVoltage,
        double currentAmps,
        double tempCelsius
    ) {}

    public default void updateInputs(TurretIOInputs inputs) {}

    public default void reset() {}

    public default void runPercentOutput(double percentOutput) {}

    public default void runVoltage(double voltage) {}

    public default void runPosition(double positionRads, double feedforward) {}

    public default void stop() {}

    public default void setPID(double kP, double kI, double kD, int slot) {}

    public default void setPIDSlot(int slot) {}
    
    public default void setBrakeMode(boolean brake) {}

    public default void setRelativeEncoderPosition(double encoderPosition) {}
}
