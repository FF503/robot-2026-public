package org.frogforce503.robot2026.subsystems.shooter.io;
import org.frogforce503.robot2026.Robot;
import org.frogforce503.robot2026.hardware.subsystemhardware.ShooterHardware;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode; //Imported reverobotics resetMode and not the SparkBase one idk if that matters though
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.FeedbackSensor;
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

public class ShooterIOSpark implements ShooterIO {
    private ShooterHardware shooterHardware;

    //Motor 1 (leader)
    @Getter private SparkBase motorLeader; 
    private RelativeEncoder encoderLeader;
    private SparkClosedLoopController controllerLeader;
    private SparkBaseConfig configLeader;

    // Motor 2 (Follower)
    @Getter private SparkBase[] motorFollowers;
    private RelativeEncoder[] encoderFollowers;
    private SparkBaseConfig[] configFollowers;

    private ClosedLoopSlot closedLoopSlot = ClosedLoopSlot.kSlot0;

    boolean isBrakeMode = false; //start in coast mode by default
    
    public ShooterIOSpark(boolean isSparkMax) {
        shooterHardware = Robot.bot.getShooterHardware(); //gets personal hardware config from RobotHardware
    
        if(isSparkMax){
            motorLeader = new SparkMax(shooterHardware.leaderId(), MotorType.kBrushless);
            configLeader = new SparkMaxConfig();

            motorFollowers = new SparkMax[shooterHardware.followerIds().length];
            configFollowers = new SparkMaxConfig[shooterHardware.followerIds().length];

            for (int i = 0; i < motorFollowers.length; i++) {
                motorFollowers[i] = new SparkMax(shooterHardware.followerIds()[i], MotorType.kBrushless);
                configFollowers[i] = new SparkMaxConfig();
            }
        }else{
            motorLeader = new SparkFlex(shooterHardware.leaderId(), MotorType.kBrushless);
            configLeader = new SparkFlexConfig();

            motorFollowers = new SparkFlex[shooterHardware.followerIds().length];
            configFollowers = new SparkFlexConfig[shooterHardware.followerIds().length];

            for (int i = 0; i < motorFollowers.length; i++) {
                motorFollowers[i] = new SparkFlex(shooterHardware.followerIds()[i], MotorType.kBrushless);
                configFollowers[i] = new SparkFlexConfig();
            }
        }
        
        encoderLeader = motorLeader.getEncoder();
        controllerLeader = motorLeader.getClosedLoopController();
         
        encoderFollowers = new RelativeEncoder[motorFollowers.length]; 
        
        for (int i = 0; i < motorFollowers.length; i++) {
            encoderFollowers[i] = motorFollowers[i].getEncoder();
        }
        

         // Configuration
        configLeader
            .inverted(shooterHardware.leaderInverted())
            .idleMode(IdleMode.kCoast)
            .smartCurrentLimit(shooterHardware.currentLimit())
            .voltageCompensation(12);
        
        configLeader.encoder
            .velocityConversionFactor(1.0); //sets the units in RPM

        configLeader.closedLoop
            .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
               .pid( shooterHardware.slot0PIDConfig().kP(),
                     shooterHardware.slot0PIDConfig().kI(),
                     shooterHardware.slot0PIDConfig().kD(),
                        ClosedLoopSlot.kSlot0)

                .pid(shooterHardware.slot1PIDConfig().kP(),
                     shooterHardware.slot1PIDConfig().kI(),
                     shooterHardware.slot1PIDConfig().kD(),
                        ClosedLoopSlot.kSlot1)

                .pid(shooterHardware.slot2PIDConfig().kP(),
                     shooterHardware.slot2PIDConfig().kI(),
                     shooterHardware.slot2PIDConfig().kD(),
                        ClosedLoopSlot.kSlot2)

                .pid(shooterHardware.slot3PIDConfig().kP(),
                     shooterHardware.slot3PIDConfig().kI(),
                     shooterHardware.slot3PIDConfig().kD(),
                        ClosedLoopSlot.kSlot3);

            //Added base configuratons can use kA and kS if needed but for now I just defined kV
        configLeader.closedLoop.feedForward.kV(shooterHardware.ffConfig().kV(),ClosedLoopSlot.kSlot0);
        configLeader.closedLoop.feedForward.kV(shooterHardware.ffConfig().kV(),ClosedLoopSlot.kSlot1);
        configLeader.closedLoop.feedForward.kV(shooterHardware.ffConfig().kV(),ClosedLoopSlot.kSlot2);
        configLeader.closedLoop.feedForward.kV(shooterHardware.ffConfig().kV(),ClosedLoopSlot.kSlot3);

        configLeader.signals
            .analogVelocityAlwaysOn(true)
            .analogVoltagePeriodMs(5) //Update voltage for follower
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
            .warningsPeriodMs(1000); // Updates once a second, warnings don't need high update rate
        
        
        motorLeader.clearFaults();
        motorLeader.configure(configLeader, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        // Configure Follower Motor - TOOD need to check however
        for (int i = 0; i < motorFollowers.length; i++) {
            configFollowers[i]
                .idleMode(IdleMode.kCoast)
                .smartCurrentLimit(shooterHardware.currentLimit());
        
            configFollowers[i].follow(
                motorLeader,                                  // follow the leader SparkBase object
                shooterHardware.followerInverteds()[i]        // per-motor invert flag
            );
        
            motorFollowers[i].clearFaults();
            motorFollowers[i].configure(
                configFollowers[i],
                ResetMode.kResetSafeParameters,
                PersistMode.kPersistParameters
            );
        }
    }
        @Override
        public void updateInputs(ShooterIOInputs inputs) {
        inputs.motorData[0] = new ShooterIOData(
            motorLeader.getLastError() == REVLibError.kOk, // connected
            encoderLeader.getVelocity(), // RPM
            motorLeader.getOutputCurrent(), // Amps
            motorLeader.getBusVoltage() * motorLeader.getAppliedOutput(), // Volts
            motorLeader.getMotorTemperature() // Celsius
        );

        for (int i = 0; i < motorFollowers.length; i++) {
            inputs.motorData[i + 1] = new ShooterIOData(
                motorFollowers[i].getLastError() == REVLibError.kOk,
                encoderFollowers[i].getVelocity(),
                motorFollowers[i].getOutputCurrent(),
                motorFollowers[i].getBusVoltage() * motorFollowers[i].getAppliedOutput(),
                motorFollowers[i].getMotorTemperature()
            );
        }

    }

    @Override
    public void runPercentOutput(double percentOutput){
        motorLeader.set(percentOutput);
    }

    @Override
    public void runVelocityRPM(double velocityRPM){
        controllerLeader.setSetpoint(velocityRPM, ControlType.kVelocity, closedLoopSlot);
        
    }

    @Override
    public void runVoltage(double voltageVolts){
        motorLeader.setVoltage(voltageVolts);
    }

        @Override
    public void reset(){
        motorLeader.clearFaults();
        motorLeader.configure(configLeader, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
        for (int i = 0; i < motorFollowers.length; i++) {
            motorFollowers[i].clearFaults();
            motorFollowers[i].configure(configFollowers[i], ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
        }
    }  
       
    @Override
    public void setPID(double kP, double kI, double kD, ClosedLoopSlot slot){
        configLeader.closedLoop.pid(kP, kI, kD, slot);   
        motorLeader.configure(configLeader, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);

        for (int i = 0; i < motorFollowers.length; i++) {
            configFollowers[i].closedLoop.pid(kP, kI, kD, slot);   
            motorFollowers[i].configure(configFollowers[i], ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
        }
    }

    @Override
    public void setPIDSlot(ClosedLoopSlot slot) {
        closedLoopSlot = slot; 
    };

    @Override
    public void stop(){
        motorLeader.stopMotor();
    }

    @Override 
    public void setFeedForward(double kV, ClosedLoopSlot slot){
        configLeader.closedLoop.feedForward.kV(kV, slot);
        motorLeader.configure(configLeader, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
        for (int i = 0; i < motorFollowers.length; i++) {
            configFollowers[i].closedLoop.feedForward.kV(kV, slot);
            motorFollowers[i].configure(configFollowers[i], ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
        }
    }
    @Override
    public void setBrakeMode(boolean brake) {
        if (isBrakeMode != brake) {
            IdleMode mode = brake ? IdleMode.kBrake : IdleMode.kCoast;
            configLeader.idleMode(mode);
            motorLeader.configure(configLeader, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    
            for (int i = 0; i < motorFollowers.length; i++) {
                configFollowers[i].idleMode(mode);
                motorFollowers[i].configure(configFollowers[i], ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
            }
            isBrakeMode = brake;
        }
    }

}
