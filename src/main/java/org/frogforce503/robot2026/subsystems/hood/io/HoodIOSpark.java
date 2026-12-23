package org.frogforce503.robot2026.subsystems.hood.io;

import org.frogforce503.lib.motorcontrol.FFConfig;
import org.frogforce503.robot2026.Robot;
import org.frogforce503.robot2026.hardware.subsystemhardware.HoodHardware;

import com.revrobotics.AbsoluteEncoder;
import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkMaxConfig;

import lombok.Getter;

public class HoodIOSpark implements HoodIO {

    private HoodHardware hoodHardware;

    @Getter private SparkBase motor;
    private AbsoluteEncoder encoder;
    private SparkBaseConfig config;

    private SparkClosedLoopController controller;
    private ClosedLoopSlot closedLoopSlot = ClosedLoopSlot.kSlot0;
    private boolean isBrakeMode = true;


    public HoodIOSpark(boolean isSparkMax){
        hoodHardware = Robot.bot.getHoodHardware(); 

        if(isSparkMax){
            motor = new SparkMax(hoodHardware.id(), MotorType.kBrushless);
            config = new SparkMaxConfig();
        }else{
            motor = new SparkFlex(hoodHardware.id(), MotorType.kBrushless);
            config = new SparkFlexConfig();
        }

        encoder = motor.getAbsoluteEncoder();
        controller = motor.getClosedLoopController();

        // Configuration
        config
            .inverted(hoodHardware.motorInverted()) //motor
            .idleMode(IdleMode.kBrake)
            .smartCurrentLimit(hoodHardware.currentLimit())
            .voltageCompensation(12);

        config.absoluteEncoder
            .zeroOffset(hoodHardware.zeroOffset())
            .zeroCentered(true)
            .inverted(hoodHardware.absoluteEncoderInverted())
            .positionConversionFactor(360) // rotations -> degrees
            .velocityConversionFactor(6); // RPM -> ?degrees per second

        config.closedLoop
            .feedbackSensor(FeedbackSensor.kAbsoluteEncoder)
            
            .pid(
                hoodHardware.slot0Config().kP(),
                hoodHardware.slot0Config().kI(),
                hoodHardware.slot0Config().kD(),
                ClosedLoopSlot.kSlot0
            )
            
            .pid(
                hoodHardware.slot1Config().kP(),
                hoodHardware.slot1Config().kI(),
                hoodHardware.slot1Config().kD(),
                ClosedLoopSlot.kSlot1
            )

            .pid(
                hoodHardware.slot2Config().kP(),
                hoodHardware.slot2Config().kI(),
                hoodHardware.slot2Config().kD(),
                ClosedLoopSlot.kSlot2
            )

            .pid(
                hoodHardware.slot3Config().kP(),
                hoodHardware.slot3Config().kI(),
                hoodHardware.slot3Config().kD(),
                ClosedLoopSlot.kSlot3
            )

            .feedForward
                .kS(hoodHardware.ffConfig().kS(), ClosedLoopSlot.kSlot0)
                .kV(hoodHardware.ffConfig().kV(), ClosedLoopSlot.kSlot0)
                .kA(hoodHardware.ffConfig().kA(), ClosedLoopSlot.kSlot0)
                
                .kS(hoodHardware.ffConfig().kS(), ClosedLoopSlot.kSlot1)
                .kV(hoodHardware.ffConfig().kV(), ClosedLoopSlot.kSlot1)
                .kA(hoodHardware.ffConfig().kA(), ClosedLoopSlot.kSlot1)
                
                .kS(hoodHardware.ffConfig().kS(), ClosedLoopSlot.kSlot2)
                .kV(hoodHardware.ffConfig().kV(), ClosedLoopSlot.kSlot2)
                .kA(hoodHardware.ffConfig().kA(), ClosedLoopSlot.kSlot2)
                
                .kS(hoodHardware.ffConfig().kS(), ClosedLoopSlot.kSlot3)
                .kV(hoodHardware.ffConfig().kV(), ClosedLoopSlot.kSlot3)
                .kA(hoodHardware.ffConfig().kA(), ClosedLoopSlot.kSlot3);

                // config.closedLoop.iZone(20);
    
        config.signals
            .absoluteEncoderPositionAlwaysOn(true)
            .absoluteEncoderVelocityAlwaysOn(true)
            .faultsAlwaysOn(true)
            .faultsPeriodMs(1000) // Updates once a second, faults don't need high update rate
            .iAccumulationAlwaysOn(true)
            .limitsPeriodMs(250) // Updates 4 times a second, PLEASE uncomment if there are limit switches attached to motor controller
            .motorTemperaturePeriodMs(1000) // Updates once a second, temperature doesn't need high update rate
            .warningsAlwaysOn(true)
            .warningsPeriodMs(1000); // Updates once a second, warnings don't need high update rate
        
        motor.clearFaults();
        motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    @Override
    public void updateInputs(HoodIOInputs inputs) {
        inputs.data = new HoodIOData(
            motor.getLastError() == REVLibError.kOk,
            encoder.getPosition(),
            encoder.getVelocity(),
            motor.getAppliedOutput() * motor.getBusVoltage(), //Actual applied output value
            motor.getOutputCurrent(),
            motor.getMotorTemperature()
        );
    }
    
    @Override
    public void reset() {
        motor.clearFaults();
        motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    @Override
    public void runPercentOutput(double percentOutput) {
        motor.set(percentOutput);
    }

    @Override
    public void runVoltage(double voltage) {
        motor.setVoltage(voltage);
    }

    @Override
    public void runPosition(double positionRads) {
        controller.setSetpoint(positionRads, ControlType.kPosition, closedLoopSlot);
    }

    @Override
    public void runPosition(double positionRads, ClosedLoopSlot slot) {
        controller.setSetpoint(positionRads, ControlType.kPosition, slot);
    }

    @Override
    public void stop() {
        motor.stopMotor();
    }

    @Override
    public void setPID(double kP, double kI, double kD, ClosedLoopSlot slot) {
        config.closedLoop.p(kP, slot);
        config.closedLoop.i(kI, slot);
        config.closedLoop.d(kD, slot);

        motor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    @Override
    public void setFeedForward(FFConfig ffConfig, ClosedLoopSlot slot) {
        config.closedLoop.feedForward
            .kS(ffConfig.kS(), slot)
            .kV(ffConfig.kV(), slot)
            .kA(ffConfig.kA(), slot);
        
        motor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    @Override
    public void setPIDSlot(ClosedLoopSlot slot) {
        closedLoopSlot = slot;
    }

    @Override
    public void setBrakeMode(boolean brake) {
        SparkBaseConfig configuration = config;
        if(isBrakeMode != brake){
            configuration.idleMode(brake ? SparkMaxConfig.IdleMode.kBrake : SparkMaxConfig.IdleMode.kCoast);
            isBrakeMode = brake;
        }
        
        motor.configure(configuration, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

}
