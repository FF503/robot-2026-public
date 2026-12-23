package org.frogforce503.robot2026.subsystems.hood;

import org.frogforce503.lib.logging.LoggedIdleModeOverride;
import org.frogforce503.lib.logging.LoggedTracer;
import org.frogforce503.lib.motorcontrol.FFConfig;
import org.frogforce503.robot2026.Robot;
import org.frogforce503.robot2026.hardware.subsystemhardware.HoodHardware;
import org.frogforce503.robot2026.subsystems.hood.io.HoodIO;
import org.frogforce503.robot2026.subsystems.hood.io.HoodIOInputsAutoLogged;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;

import com.revrobotics.spark.ClosedLoopSlot;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.trajectory.TrapezoidProfile.State;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import lombok.Getter;
import lombok.Setter;

public class Hood extends SubsystemBase {
    //IO
    private final HoodHardware hoodHardware = Robot.bot.getHoodHardware();
    private final HoodIO hoodIO;  
    private final HoodIOInputsAutoLogged hoodInputs = new HoodIOInputsAutoLogged();

    //Constants
    @Getter @Setter private TrapezoidProfile hoodProfile;

    // Control
    private State hoodGoalTargetAngleState = new State(HoodConstants.START_ANGLE, 0.0);
    // private State hoodSetPointAngleState = new State(HoodConstants.START_ANGLE, 0.0);

    //boolean logic
    // private boolean shouldHoodRunProfile = true;
    private boolean hoodAtGoal = false;
    private LoggedNetworkBoolean hoodIdleModeOverride = new LoggedNetworkBoolean("Tuning/Hood/Coast Mode", false);

    public Hood(HoodIO io) {
        this.hoodIO = io;
         hoodProfile = new TrapezoidProfile(
            new TrapezoidProfile.Constraints(
                hoodHardware.maxVelocity(),
                hoodHardware.maxAcceleration()
            )
        );
    }
    
    @Override
    public void periodic() {
        LoggedTracer.reset();
       
        hoodIO.updateInputs(hoodInputs);

        Logger.processInputs("Hood", hoodInputs);

        hoodAtGoal = isHoodAtAngle(hoodGoalTargetAngleState.position, HoodConstants.kTolerance);

        // if (shouldHoodRunProfile) {
        //     // hoodSetPointAngleState = 
        //     // hoodProfile.calculate(
        //     //     LoggedRobot.defaultPeriodSecs, 
        //     //     hoodSetPointAngleState, 
        //     //     hoodGoalTargetAngleState);
        //     hoodIO.runPosition(hoodGoalTargetAngleState.position);
        // } else {
        // hoodSetPointAngleState = new State(hoodInputs.data.position(),hoodInputs.data.velocity());
        // }

        if (hoodIdleModeOverride.get()) {
            hoodIO.setBrakeMode(false);
        } else if (hoodIdleModeOverride.get()) {
            hoodIO.setBrakeMode(true);
        }

        // Log state
        // Logger.recordOutput("Hood/Profile/Setpoint Position", hoodSetPointAngleState.position);
        // Logger.recordOutput("Hood/Profile/Setpoint Velocity", hoodSetPointAngleState.velocity);
        Logger.recordOutput("Hood/Profile/Goal Position", hoodGoalTargetAngleState.position);
        Logger.recordOutput("Hood/At Goal", hoodAtGoal);

        // Record cycle time
        LoggedTracer.record("Hood");
    }

    //Getting methods
    public double getHoodAngle() {
        return hoodInputs.data.position();
    }

    public double getHoodVelocity() {
        return hoodInputs.data.velocity();
    }

    // Actions
    public void setHoodPID(double kP, double kI, double kD, ClosedLoopSlot slot) {
        hoodIO.setPID(kP, kI, kD, slot);
    }

    public void setHoodFeedForward(FFConfig ffConfig, ClosedLoopSlot slot) {
        hoodIO.setFeedForward(ffConfig, slot);
    }

    public void setBrakeMode(boolean enabled) {
        hoodIO.setBrakeMode(enabled);
    }

    public void runVolts(double volts) {
        // this.shouldHoodRunProfile = false;
        hoodIO.runVoltage(volts);
    }

    public void setAngle(double angleDegrees) {
        angleDegrees = MathUtil.clamp(angleDegrees, hoodHardware.minAngle(), hoodHardware.maxAngle());
        this.hoodGoalTargetAngleState = new State(angleDegrees, 0.0);
        hoodIO.runPosition(hoodGoalTargetAngleState.position);
    }

    public void toZero(){
        hoodIO.runPosition(hoodGoalTargetAngleState.position, ClosedLoopSlot.kSlot1);
    }

    public void stop() {
        hoodIO.stop();
    }

    public boolean atGoal() {
        return hoodAtGoal;
    }

    //Logic methods
    public boolean isHoodAtAngle(double angleDegrees, double tolerance) {
        return MathUtil.isNear(angleDegrees, getHoodAngle(), tolerance);
    }  
}