package org.frogforce503.robot2026.subsystems.intake.pivotIO;

import org.littletonrobotics.junction.AutoLog;

import com.revrobotics.spark.ClosedLoopSlot;

public interface IntakePivotIO {
    @AutoLog
    public class IntakePivotIOInputs {
        public IntakePivotIOData data = new IntakePivotIOData(
            false, 
            0, 
            0, 
            0, 
            0, 
            0
        );
    }

    public record IntakePivotIOData (
        boolean connected,
        double position,
        double velocity,
        double appliedVoltage,
        double currentAmps,
        double tempCelsius
    ) {}

    public default void updateInputs(IntakePivotIOInputs inputs) {}

    public default void reset() {}

    public default void runPercentOutput(double percentOutput){}

    public default void runVoltage(double voltage) {}

    public default void runPosition(double positionRads) {}

    public default void runPosition(double positionRads,double feedForward) {}

    public default void stop() {}

    public default void setPID(double kP, double kI, double kD, ClosedLoopSlot slot) {}

    public default void setFeedforward(double kCos, ClosedLoopSlot slot) {}

    public default void setPIDSlot(ClosedLoopSlot slot) {}
    
    public default void setBrakeMode(boolean brake) {}

   // public default void setRelativeEncoderPosition(double encoderPosition) {}

    // public default void runVelocity(double velocityRadsPerSec) {}
}