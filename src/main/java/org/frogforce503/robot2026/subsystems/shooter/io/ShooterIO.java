package org.frogforce503.robot2026.subsystems.shooter.io;

import java.util.Arrays;

import org.frogforce503.robot2026.Robot;
import org.littletonrobotics.junction.AutoLog;

import com.revrobotics.spark.ClosedLoopSlot;

public interface ShooterIO {

    @AutoLog
    public class ShooterIOInputs {
        public ShooterIOData[] motorData = Arrays.stream(new ShooterIOData[1+Robot.bot.getShooterHardware().followerIds().length])
            .map(data -> new ShooterIOData(false, 0, 0, 0, 0))
            .toArray(ShooterIOData[]::new);
    }
    
    public record ShooterIOData (
        boolean connected,
        double velocityRPM,
        double currentAmps, 
        double voltageVolts,
        double temperatureCelsius
    ) {}

    public default void updateInputs(ShooterIOInputs inputs) {}

    public default void runPercentOutput(double percentOutput) {}

    public default void runVelocityRPM(double velocityRPM) {}

    public default void runVoltage(double voltageVolts) {}

    public default void reset() {} 

    public default void stop() {}

    public default void setPID(double kP, double kI, double kD, ClosedLoopSlot slot) {}

    public default void setPIDSlot(ClosedLoopSlot slot) {}

    public default void setBrakeMode(boolean brake) {} 
    
    public default void setFeedForward(double kV, ClosedLoopSlot slot) {}

}
