package org.frogforce503.robot2026.subsystems.indexer.io;

import org.frogforce503.robot2026.hardware.subsystemhardware.IndexerHardware;
import org.frogforce503.lib.motorcontrol.SparkUtil;
import org.frogforce503.lib.motorcontrol.FFConfig;
import org.frogforce503.robot2026.Robot;
import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.math.filter.Debouncer;
import lombok.Getter;

public class IndexerIOSpark implements IndexerIO {
    // Hardware
    protected IndexerHardware indexerHardware;

    //Motor objects
    @Getter private final SparkBase motor;

    //Encoder  
    private final RelativeEncoder encoder;

    // Control
    private boolean isSparkMax;
    private final SparkClosedLoopController controller;

    // Config
    private SparkBaseConfig config;
    
    // Filters
    private final Debouncer connectedDebouncer = new Debouncer(.25);
    
    public IndexerIOSpark(boolean isSparkFlex , boolean isCarWash) {
        this.isSparkMax = isSparkFlex;

        if(isCarWash) {
            indexerHardware = Robot.bot.getCarWashHardware();
        } else {
            indexerHardware = Robot.bot.getFastLaneHardware();
        }

        if(isSparkFlex) {
            motor = new SparkFlex(indexerHardware.Id(), MotorType.kBrushless);
            config = new SparkFlexConfig();
        } else {
            motor = new SparkMax(indexerHardware.Id(), MotorType.kBrushless);
            config = new SparkMaxConfig();
        }
        controller = motor.getClosedLoopController();
        encoder = motor.getEncoder();
    
        config
        .inverted(indexerHardware.inverted())
        .idleMode(IdleMode.kBrake)
        .smartCurrentLimit(indexerHardware.currentLimit())
        .voltageCompensation(12);
  

        config.encoder
            .positionConversionFactor(1/indexerHardware.mechanismRatio())
            .velocityConversionFactor(1/indexerHardware.mechanismRatio()); // RPM

        config
            .closedLoop
                .feedbackSensor(FeedbackSensor.kPrimaryEncoder)

                .pid(indexerHardware.Slot0Config().kP(),
                     indexerHardware.Slot0Config().kI(),
                     indexerHardware.Slot0Config().kD(),
                        ClosedLoopSlot.kSlot0)

                .pid(indexerHardware.Slot1Config().kP(),
                     indexerHardware.Slot1Config().kI(),
                     indexerHardware.Slot1Config().kD(),
                        ClosedLoopSlot.kSlot1)

                .pid(indexerHardware.Slot2Config().kP(),
                     indexerHardware.Slot2Config().kI(),
                     indexerHardware.Slot2Config().kD(),
                        ClosedLoopSlot.kSlot2)

                .pid(indexerHardware.Slot3Config().kP(),
                     indexerHardware.Slot3Config().kI(),
                     indexerHardware.Slot3Config().kD(),
                        ClosedLoopSlot.kSlot3);

        config.closedLoop.feedForward.kS(indexerHardware.feedforward().kS(),ClosedLoopSlot.kSlot0);
        config.closedLoop.feedForward.kS(indexerHardware.feedforward().kS(),ClosedLoopSlot.kSlot1); 
        config.closedLoop.feedForward.kS(indexerHardware.feedforward().kS(),ClosedLoopSlot.kSlot2);
        config.closedLoop.feedForward.kS(indexerHardware.feedforward().kS(),ClosedLoopSlot.kSlot3);

        config.closedLoop.feedForward.kV(indexerHardware.feedforward().kV(),ClosedLoopSlot.kSlot0);
        config.closedLoop.feedForward.kV(indexerHardware.feedforward().kV(),ClosedLoopSlot.kSlot1); 
        config.closedLoop.feedForward.kV(indexerHardware.feedforward().kV(),ClosedLoopSlot.kSlot2);
        config.closedLoop.feedForward.kV(indexerHardware.feedforward().kV(),ClosedLoopSlot.kSlot3);

        SparkUtil.configureVelocitySignals(config.signals);

        motor.clearFaults();
        motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    @Override
    public void updateInputs(IndexerIOInputs inputs) {
        inputs.data =
            new IndexerIOData(
                connectedDebouncer.calculate(motor.getLastError() == REVLibError.kOk),
                encoder.getVelocity(),
                motor.getAppliedOutput() * motor.getBusVoltage(),
                motor.getOutputCurrent(),
                motor.getMotorTemperature()
        );
    }
  
    

    @Override 
    public void runPercentOutput(double percentOutput) {
        motor.set(percentOutput);
    }

    @Override
    public void runVolts(double volts) {
       motor.setVoltage(volts);
    }

    @Override
    public void runVelocity(double velocity) {
        controller.setSetpoint(velocity, ControlType.kVelocity);
    }
    
    @Override 
    public void setFeedForward(FFConfig feedforward, int slot) {
        SparkBaseConfig configuration;
        configuration = isSparkMax ? new SparkMaxConfig() : new SparkFlexConfig();
        configuration.closedLoop.feedForward.kS(feedforward.kS());
        configuration.closedLoop.feedForward.kV(feedforward.kV());
        motor.clearFaults();
        motor.configure(configuration, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    @Override
    public void stop() {
        motor.stopMotor();
        
    }

    @Override
    public void setPID(double kP, double kI, double kD, ClosedLoopSlot slot ) {
        SparkBaseConfig configuration;
        configuration = isSparkMax ? new SparkMaxConfig() : new SparkFlexConfig();
        configuration.closedLoop.pid(kP, kI, kD, slot);
        motor.clearFaults();
        motor.configure(configuration, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    @Override
    public void setBrakeMode(boolean enabled) {
        SparkBaseConfig configuration;
        configuration = isSparkMax ? new SparkMaxConfig() : new SparkFlexConfig();
        configuration.idleMode(enabled ? IdleMode.kBrake : IdleMode.kCoast);
        motor.clearFaults();
        motor.configure(configuration, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);

    }
}