package org.frogforce503.robot2026.subsystems.intake.rollerIO;

import org.littletonrobotics.junction.AutoLog;

import com.revrobotics.spark.ClosedLoopSlot;


public interface IntakeRollerIO {
    @AutoLog
    public class IntakeRollerIOInputs {
        public IntakeRollerIOData leaderData = new IntakeRollerIOData(
            false, 
            0,
            0, 
            0,
            0
        );

        public IntakeRollerIOData followerData = new IntakeRollerIOData(
            false, 
            0,
            0, 
            0,
            0
        );
    }

    public record IntakeRollerIOData (
        boolean connected,    
        double velocity,
        double currentAmps,
        double appliedVoltage,
        double tempCelsius
    ) {}

    public default void updateInputs(IntakeRollerIOInputs inputs) {}

    public default void reset() {}

    public default void runPercentOutput(double percentOutput) {}

    public default void runVoltage(double voltage) {}

    public default void stop() {}

    public default void setPID(double kP, double kI, double kD, ClosedLoopSlot slot) {}

    public default void setPIDSlot(ClosedLoopSlot slot) {}
    
    public default void setBrakeMode(boolean enabled) {}

    public default void runVelocity(double velocity) {}

    public default void setFeedforward(double kV, ClosedLoopSlot slot) {}

    // public default void setRelativeEncoderPosition(double encoderPosition) {}
}

