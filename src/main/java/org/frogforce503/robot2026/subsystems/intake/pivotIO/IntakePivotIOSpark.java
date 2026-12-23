package org.frogforce503.robot2026.subsystems.intake.pivotIO;

import org.frogforce503.robot2026.Robot;
import org.frogforce503.robot2026.hardware.subsystemhardware.IntakeHardware;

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
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkMaxConfig;

import lombok.Getter;

public class IntakePivotIOSpark implements IntakePivotIO {
    private  IntakeHardware intakeHardware;

    @Getter private SparkBase motor;
    private AbsoluteEncoder encoder;
    private SparkClosedLoopController controller;

    private ClosedLoopSlot closedLoopSlot = ClosedLoopSlot.kSlot0;
    private boolean isBrakeMode = true;


    private SparkBaseConfig config;


    public IntakePivotIOSpark(boolean isPivotSparkFlex) {
        intakeHardware = Robot.bot.getIntakeHardware();

        if(isPivotSparkFlex){
            motor = new SparkFlex(intakeHardware.pivotID(), MotorType.kBrushless);

            config = new SparkFlexConfig();
        }else{
            motor = new SparkMax(intakeHardware.pivotID(), MotorType.kBrushless);

            config = new SparkMaxConfig();
        }
        
        encoder = motor.getAbsoluteEncoder();
        controller = motor.getClosedLoopController();

        // ---------------------------- CONFIG ---------------------------- 
        //General Configuration

        config
            .inverted(intakeHardware.pivotMotorInverted())//Motor and absolute inversions are opposite
            .idleMode(IdleMode.kBrake)
            .smartCurrentLimit(intakeHardware.pivotCurrentLimit())
            .voltageCompensation(12);

        config.encoder
            .positionConversionFactor(360 / intakeHardware.pivotMechanismRatio())
            .velocityConversionFactor(6 / intakeHardware.pivotMechanismRatio());

        //Absolute encoder config
        config.absoluteEncoder
            .inverted(intakeHardware.pivotAbsoluteEncoderInverted())
            .zeroOffset(intakeHardware.pivotZeroOffset())
            .zeroCentered(true) //Sets the position output from [0,1) to (-0.5,0.5]
            .positionConversionFactor(360) //Sets the units from rotations -> degrees
            .velocityConversionFactor(6); //Sets the units from RPM -> deg/s

        //Configuring PIDs
        config.closedLoop
            .feedbackSensor(FeedbackSensor.kAbsoluteEncoder)
            .pid(
                intakeHardware.pivotSlot0Config().kP(),
                intakeHardware.pivotSlot0Config().kI(),
                intakeHardware.pivotSlot0Config().kD(),
                ClosedLoopSlot.kSlot0
            )
            .pid(
                intakeHardware.pivotSlot1Config().kP(),
                intakeHardware.pivotSlot1Config().kI(),
                intakeHardware.pivotSlot1Config().kD(),
                ClosedLoopSlot.kSlot1
            )
            .pid(
                intakeHardware.pivotSlot2Config().kP(),
                intakeHardware.pivotSlot2Config().kI(),
                intakeHardware.pivotSlot2Config().kD(),
                ClosedLoopSlot.kSlot2
            )
            .pid(
                intakeHardware.pivotSlot3Config().kP(),
                intakeHardware.pivotSlot3Config().kI(),
                intakeHardware.pivotSlot3Config().kD(),
                ClosedLoopSlot.kSlot3
            );

            //Configure feedforward
            //If you wanted kG, must set kCos to 0
            config.closedLoop.feedForward
                .kCos(0,ClosedLoopSlot.kSlot0)
                .kCosRatio(360); //Degrees back to rotations

            //Configure signals
            config.signals
                .appliedOutputPeriodMs(20)     //see what voltage motor is using
                .outputCurrentPeriodMs(100)    //catch current spikes
                .busVoltagePeriodMs(100)       //monitor battery voltage
                .faultsAlwaysOn(true)
                .faultsPeriodMs(1000) // Updates once a second, faults don't need high update rate
                .iAccumulationAlwaysOn(true) // tracks the integral accumulator for PID
                .motorTemperaturePeriodMs(1000)
                .primaryEncoderPositionAlwaysOn(true)
                .primaryEncoderPositionPeriodMs(20)
                .primaryEncoderVelocityAlwaysOn(true)
                .primaryEncoderVelocityPeriodMs(20) // Updates at robot loop rate
                .warningsAlwaysOn(true)
                .warningsPeriodMs(1000); // Updates once a second, warnings don't need high update rate

        motor.clearFaults();
        // Apply configuration to the motor (persist safe parameters by default)
        motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        
    }

    @Override
    public void updateInputs(IntakePivotIOInputs inputs) {
        inputs.data = new IntakePivotIOData(
            motor.getLastError() == REVLibError.kOk,
            encoder.getPosition(),
            encoder.getVelocity(),
            motor.getBusVoltage()*motor.getAppliedOutput(),
            motor.getOutputCurrent(),
            motor.getMotorTemperature()
        );

    }

    @Override
    public void runPercentOutput(double percentOutput){
        motor.set(percentOutput);
    }

    @Override
    public void runVoltage(double voltageVolts){
        motor.setVoltage(voltageVolts);
    }
    
    @Override
    public void reset(){
        motor.clearFaults();
        motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    } 
    @Override
    public void stop(){
        motor.stopMotor();
    }

    @Override
    public void setBrakeMode(boolean brake) {
        if(isBrakeMode != brake){
            SparkMaxConfig configuration = new SparkMaxConfig();
            configuration.idleMode(brake ? SparkMaxConfig.IdleMode.kBrake : SparkMaxConfig.IdleMode.kCoast);

            motor.configure(configuration, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);

            isBrakeMode = brake;
        }
    }

    @Override
    public void runPosition(double position) {
        controller.setSetpoint(position, ControlType.kPosition, closedLoopSlot);
    }

    @Override
    public void runPosition(double position, double feedForward) {
        controller.setSetpoint(position, ControlType.kPosition, closedLoopSlot, feedForward);
    }

    @Override
    public void setPID(double kP, double kI, double kD, ClosedLoopSlot slot){
        SparkMaxConfig configuration = new SparkMaxConfig();
        configuration.closedLoop.pid(kP,kI,kD, slot);
        
        motor.configure(configuration, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }
    
    @Override
    public void setPIDSlot(ClosedLoopSlot slot){
        closedLoopSlot = slot;
    }

    @Override
    public void setFeedforward(double kCos, ClosedLoopSlot slot){
        SparkMaxConfig configuration = new SparkMaxConfig();
        configuration.closedLoop.feedForward.kCos(kCos, slot);
        
        motor.configure(configuration, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }
}