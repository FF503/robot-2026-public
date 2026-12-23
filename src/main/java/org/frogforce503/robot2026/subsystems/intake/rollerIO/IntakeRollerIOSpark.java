package org.frogforce503.robot2026.subsystems.intake.rollerIO;

import org.frogforce503.robot2026.Robot;
import org.frogforce503.robot2026.hardware.subsystemhardware.IntakeHardware;

import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;

import lombok.Getter;


public class IntakeRollerIOSpark implements IntakeRollerIO {

    private IntakeHardware intakeHardware;

    @Getter private SparkBase motorLeader;
    private RelativeEncoder encoderLeader;
    private SparkClosedLoopController controllerLeader;
    private SparkBaseConfig configLeader;

    @Getter private SparkBase motorFollower; 
    private RelativeEncoder encoderFollower;
    private SparkBaseConfig configFollower;


    private ClosedLoopSlot closedLoopSlot = ClosedLoopSlot.kSlot0;
    private boolean isBrakeMode = true;


    public IntakeRollerIOSpark(boolean isRollerSparkFlex) {
        intakeHardware = Robot.bot.getIntakeHardware();

        if(isRollerSparkFlex){
            motorLeader = new SparkFlex(intakeHardware.rollerLeaderID(), MotorType.kBrushless);
            configLeader = new SparkFlexConfig();

            motorFollower = new SparkFlex(intakeHardware.rollerFollowerID(), MotorType.kBrushless);
            configFollower = new SparkFlexConfig();

        }else{
            motorLeader = new SparkMax(intakeHardware.rollerLeaderID(), MotorType.kBrushless);
            configLeader = new SparkMaxConfig();

            motorFollower = new SparkMax(intakeHardware.rollerFollowerID(), MotorType.kBrushless);
            configFollower = new SparkMaxConfig();
        }
        
        encoderLeader = motorLeader.getEncoder();
        encoderFollower = motorFollower.getEncoder();

        controllerLeader = motorLeader.getClosedLoopController();

        // ---------------------------- CONFIG ---------------------------- 

        //General Configuration
        configLeader
            .inverted(intakeHardware.rollerLeaderInverted())
            .idleMode(IdleMode.kCoast)
            .smartCurrentLimit(intakeHardware.rollerCurrentLimit())
            .voltageCompensation(12);


        //Absolute encoder config
        configLeader.encoder
            .velocityConversionFactor(1.0); 

        //Configuring PIDs
        configLeader.closedLoop
            .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
            .pid(
                intakeHardware.rollerSlot0Config().kP(),
                intakeHardware.rollerSlot0Config().kI(),
                intakeHardware.rollerSlot0Config().kD(),
                ClosedLoopSlot.kSlot0
            )
            .pid(
                intakeHardware.rollerSlot1Config().kP(),
                intakeHardware.rollerSlot1Config().kI(),
                intakeHardware.rollerSlot1Config().kD(),
                ClosedLoopSlot.kSlot1
            )
            .pid(
                intakeHardware.rollerSlot2Config().kP(),
                intakeHardware.rollerSlot2Config().kI(),
                intakeHardware.rollerSlot2Config().kD(),
                ClosedLoopSlot.kSlot2
            )
            .pid(
                intakeHardware.rollerSlot3Config().kP(),
                intakeHardware.rollerSlot3Config().kI(),
                intakeHardware.rollerSlot3Config().kD(),
                ClosedLoopSlot.kSlot3
            );

        //Configure feedforward
        configLeader.closedLoop.feedForward.kV(intakeHardware.kV(),ClosedLoopSlot.kSlot0);
        configLeader.closedLoop.feedForward.kV(intakeHardware.kV(),ClosedLoopSlot.kSlot1);
        configLeader.closedLoop.feedForward.kV(intakeHardware.kV(),ClosedLoopSlot.kSlot2);
        configLeader.closedLoop.feedForward.kV(intakeHardware.kV(),ClosedLoopSlot.kSlot3);

        //Configure signals
        configLeader.signals
            .appliedOutputPeriodMs(20)     //see what voltage motor is using
            .outputCurrentPeriodMs(100)    //catch current spikes
            .busVoltagePeriodMs(100)       //monitor battery voltage
            .faultsAlwaysOn(true)
            .faultsPeriodMs(1000) // Updates once a second, faults don't need high update rate
            .iAccumulationAlwaysOn(true) // tracks the integral accumulator for PID
            .motorTemperaturePeriodMs(1000)
            .primaryEncoderVelocityAlwaysOn(true)
            .primaryEncoderVelocityPeriodMs(20) // Updates at robot loop rate
            .warningsAlwaysOn(true)
            .warningsPeriodMs(1000); // Updates once a second, warnings don't need high update rate

        motorLeader.clearFaults();
        motorLeader.configure(configLeader, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters); 
    
        //Follower Configuration
        configFollower
            .idleMode(IdleMode.kCoast)
            .smartCurrentLimit(intakeHardware.rollerCurrentLimit());

        configFollower.encoder
            .velocityConversionFactor(1.0); //sets the units in RPM

        configFollower.signals
            .appliedOutputPeriodMs(20)        //see what voltage motor is using
            .outputCurrentPeriodMs(100)       //catch current spikes
            .busVoltagePeriodMs(100)          //monitor battery voltage
            .faultsAlwaysOn(true)
            .faultsPeriodMs(1000) // Updates once a second, faults don't need high update rate
            .iAccumulationAlwaysOn(true) // tracks the integral accumulator for PID
            .motorTemperaturePeriodMs(1000) // Updates once a second, temperature doesn't need high update rate
            .primaryEncoderVelocityAlwaysOn(true)
            .primaryEncoderVelocityPeriodMs(20) // Updates at robot loop rate
            .warningsAlwaysOn(true)
            .warningsPeriodMs(1000);
        
        configFollower.follow(motorLeader, intakeHardware.rollerFollowerInverted());
        motorFollower.clearFaults();
        motorFollower.configure(configFollower, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    
    }
        
    @Override
    public void updateInputs(IntakeRollerIOInputs inputs) {
        inputs.leaderData = new IntakeRollerIOData(
            motorLeader.getLastError() == REVLibError.kOk,
            encoderLeader.getVelocity(),
            motorLeader.getOutputCurrent(),
            motorLeader.getBusVoltage() * motorLeader.getAppliedOutput(),
            motorLeader.getMotorTemperature()
        );
        inputs.followerData = new IntakeRollerIOData(
            motorFollower.getLastError() == REVLibError.kOk,
            encoderFollower.getVelocity(),
            motorFollower.getOutputCurrent(),
            motorFollower.getBusVoltage() * motorFollower.getAppliedOutput(),
            motorFollower.getMotorTemperature()
        );
    }
        
    @Override
    public void reset() {
        motorLeader.clearFaults();
        motorLeader.configure(configLeader, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        motorFollower.clearFaults();
        motorFollower.configure(configFollower, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    @Override
    public void runPercentOutput(double percentOutput) {
        motorLeader.set(percentOutput);
    }

    @Override
    public void runVoltage(double voltage) {
        motorLeader.setVoltage(voltage);
    }

    @Override
    public void stop() {
        motorLeader.stopMotor();
    }

    @Override
    public void setPID(double kP, double kI, double kD, ClosedLoopSlot slot){
        configLeader.closedLoop.pid(kP,kI,kD, slot);
        motorLeader.configure(configLeader, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    @Override
    public void setPIDSlot(ClosedLoopSlot slot){
        closedLoopSlot = slot;
    }

    @Override
    public void setFeedforward(double kV, ClosedLoopSlot slot){
       
        configLeader.closedLoop.feedForward.kV(kV, slot);
        
        motorLeader.configure(configLeader, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    @Override
    public void setBrakeMode(boolean brake) {
        if(isBrakeMode != brake){
            IdleMode mode = brake ? IdleMode.kBrake : IdleMode.kCoast;
            configLeader.idleMode(mode);
            motorLeader.configure(configLeader, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
            configFollower.idleMode(mode);
            motorFollower.configure(configFollower, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
            isBrakeMode = brake;
        } 
    }

    @Override
    public void runVelocity(double velocity) {
        controllerLeader.setSetpoint(velocity, ControlType.kVelocity, closedLoopSlot);
    }
}