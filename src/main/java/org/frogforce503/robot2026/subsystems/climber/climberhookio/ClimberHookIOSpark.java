package org.frogforce503.robot2026.subsystems.climber.climberhookio;


import org.frogforce503.lib.motorcontrol.SparkUtil;
import org.frogforce503.robot2026.Robot;
import org.frogforce503.robot2026.hardware.subsystemhardware.ClimberHardware;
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
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DigitalInput;
import lombok.Getter;

public class ClimberHookIOSpark implements ClimberHookIO {

     // Hardware
    @Getter private final SparkBase motor;
    private final RelativeEncoder encoder; 
    private ClimberHardware climberHardware;

    private final DigitalInput limitSwitch;
    private ClosedLoopSlot closedLoopSlot = ClosedLoopSlot.kSlot0;

    // Control
    private final SparkClosedLoopController controller;

    // Config
    private SparkBaseConfig config; 

    // Filters
    private final Debouncer connectedDebouncer = new Debouncer(.5);

    public ClimberHookIOSpark(boolean isHookSparkMax){
         climberHardware = Robot.bot.getClimberHardware();

        if(isHookSparkMax){
            motor = new SparkMax(climberHardware.hookId(), MotorType.kBrushless);
            config = new SparkMaxConfig();
        }else{
            motor = new SparkFlex(climberHardware.hookId(), MotorType.kBrushless);
            config = new SparkFlexConfig();
        }
    
        // Initialize motor
        encoder = motor.getEncoder();
        controller = motor.getClosedLoopController();

        // Initialize limit switch
        limitSwitch = new DigitalInput(climberHardware.hookLimitSwitchId());

        // Configure motor
        config.inverted(climberHardware.hookInverted());
        config.idleMode(IdleMode.kBrake);
        config.smartCurrentLimit(climberHardware.hookCurrentLimit());
        config.voltageCompensation(12.0);

        config
            .encoder
                .positionConversionFactor(Units.rotationsToRadians(1/climberHardware.hookMechanismRatio()) * climberHardware.hookPulleyRadius())
                .velocityConversionFactor(Units.rotationsPerMinuteToRadiansPerSecond(1/climberHardware.hookMechanismRatio()) * climberHardware.hookPulleyRadius());
       
       config.closedLoop
         .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
         .pid(
             climberHardware.hookSlot0Config().kP(),
             climberHardware.hookSlot0Config().kI(),
             climberHardware.hookSlot0Config().kD(),
             ClosedLoopSlot.kSlot0
         )
         .pid(
             climberHardware.hookSlot1Config().kP(),
             climberHardware.hookSlot1Config().kI(),
             climberHardware.hookSlot1Config().kD(),
             ClosedLoopSlot.kSlot1
         )
         .pid(
             climberHardware.hookSlot2Config().kP(),
             climberHardware.hookSlot2Config().kI(),
             climberHardware.hookSlot2Config().kD(),
             ClosedLoopSlot.kSlot2
         )
         .pid(
             climberHardware.hookSlot3Config().kP(),
             climberHardware.hookSlot3Config().kI(),
             climberHardware.hookSlot3Config().kD(),
             ClosedLoopSlot.kSlot3
         )

         .feedForward
            .kG(climberHardware.hookFFConfig().kG(), ClosedLoopSlot.kSlot0)
            .kG(climberHardware.hookFFConfig().kG(), ClosedLoopSlot.kSlot1)
            .kG(climberHardware.hookFFConfig().kG(), ClosedLoopSlot.kSlot2)
            .kG(climberHardware.hookFFConfig().kG(), ClosedLoopSlot.kSlot3)

            .kS(climberHardware.hookFFConfig().kS(), ClosedLoopSlot.kSlot0)
            .kS(climberHardware.hookFFConfig().kS(), ClosedLoopSlot.kSlot1)
            .kS(climberHardware.hookFFConfig().kS(), ClosedLoopSlot.kSlot2)
            .kS(climberHardware.hookFFConfig().kS(), ClosedLoopSlot.kSlot3);

        SparkUtil.optimizeSignals(config, false, false);

        motor.clearFaults();

        // Apply configuration
        SparkUtil.configure(motor, config, true);

        resetEncoder(); 
    }

    @Override    
    public void updateInputs(ClimberHookIOInputs inputs) {
        inputs.data =
            new ClimberHookIOData(
                connectedDebouncer.calculate(motor.getLastError() == REVLibError.kOk),
                encoder.getPosition(),
                encoder.getVelocity(),
                motor.getAppliedOutput() * motor.getBusVoltage(),
                motor.getOutputCurrent(),
                motor.getMotorTemperature(),
                !limitSwitch.get());
    }

    @Override
    public void runOpenLoop(double output) {
        motor.set(output);
    }

    @Override
    public void runVolts(double volts) {
        motor.setVoltage(volts);
    }

    @Override
    public void runPosition(double position) {
        controller.setSetpoint(position, ControlType.kPosition, closedLoopSlot);
    }

    @Override
    public void stop() {
        motor.stopMotor();
    }

    @Override
    public void setPID(double kP, double kI, double kD, ClosedLoopSlot slot) {
        config.closedLoop.pid(kP, kI, kD, slot);
        SparkUtil.configure(motor, config, false);
    }

    @Override
    public void setPIDSlot(ClosedLoopSlot slot){
        closedLoopSlot = slot;
    }

    @Override
    public void setBrakeMode(boolean enabled) {
        config.idleMode(enabled ? IdleMode.kBrake : IdleMode.kCoast);
        SparkUtil.configure(motor, config, false);
    }

    @Override
    public void resetEncoder() {
        encoder.setPosition(0.0);
    }

    @Override
    public void setHookFeedForwardKg(double kG, ClosedLoopSlot slot){
        config.closedLoop.feedForward.kG(kG, slot);
        motor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    @Override 
    public void setHookFeedForwardKs(double kS, ClosedLoopSlot slot){
        config.closedLoop.feedForward.kS(kS, slot);
        motor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters); 
    }
}
