package org.frogforce503.robot2026.subsystems.turret.io;

import org.frogforce503.robot2026.Robot;
import org.frogforce503.robot2026.hardware.subsystemhardware.TurretHardware;

import com.revrobotics.AbsoluteEncoder;
import com.revrobotics.REVLibError;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.math.MathUtil;
import lombok.Getter;

public class TurretIOSpark implements TurretIO {
    private TurretHardware turretHardware;

    @Getter private SparkMax motor;
    RelativeEncoder relativeEncoder;
    AbsoluteEncoder absoluteEncoder;
    private SparkMaxConfig config;

    private SparkClosedLoopController controller;
    private ClosedLoopSlot closedLoopSlot = ClosedLoopSlot.kSlot0;

    public TurretIOSpark() {
        turretHardware = Robot.bot.getTurretHardware();

        motor = new SparkMax(turretHardware.id(), MotorType.kBrushless);
        relativeEncoder = motor.getEncoder();
        absoluteEncoder = motor.getAbsoluteEncoder();
        config = new SparkMaxConfig();


        controller = motor.getClosedLoopController();

        // Configuration
        config.inverted(turretHardware.motorInverted());
        config.idleMode(IdleMode.kBrake);
        config.smartCurrentLimit(turretHardware.currentLimit());
        config.voltageCompensation(12);

        config.closedLoop
            .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
            .pid(turretHardware.slot0PIDConfig().kP(), turretHardware.slot0PIDConfig().kI(), turretHardware.slot0PIDConfig().kD(), ClosedLoopSlot.kSlot0)
            .pid(turretHardware.slot1PIDConfig().kP(), turretHardware.slot1PIDConfig().kI(), turretHardware.slot1PIDConfig().kD(), ClosedLoopSlot.kSlot1)
            .pid(turretHardware.slot2PIDConfig().kP(), turretHardware.slot2PIDConfig().kI(), turretHardware.slot2PIDConfig().kD(), ClosedLoopSlot.kSlot2)
            .pid(turretHardware.slot3PIDConfig().kP(), turretHardware.slot3PIDConfig().kI(), turretHardware.slot3PIDConfig().kD(), ClosedLoopSlot.kSlot3);
        
        config
            .encoder
                .positionConversionFactor((1 / turretHardware.mechanismRatio()) * (2 * Math.PI)) // convert rotations to radians
                .velocityConversionFactor((1 / turretHardware.mechanismRatio()) * (2 * Math.PI) / 60) // convert RPM to rad/sec
                .uvwMeasurementPeriod(10)
                .uvwAverageDepth(2);

        config
            .absoluteEncoder
                .inverted(turretHardware.absoluteEncoderInverted())
                .zeroOffset(turretHardware.absoluteEncoderZeroOffset())
                .positionConversionFactor(2 * Math.PI) // convert rotations to radians
                .velocityConversionFactor(2 * Math.PI / 60) // convert RPM to rad/sec
                .zeroCentered(true)
                .averageDepth(2)
                .setSparkMaxDataPortConfig();

        
        config.signals
            .absoluteEncoderPositionAlwaysOn(true)
            .absoluteEncoderVelocityAlwaysOn(true)
            .analogPositionAlwaysOn(false) 
            .analogVelocityAlwaysOn(false) 
            .analogVoltageAlwaysOn(false) 
            .externalOrAltEncoderPositionAlwaysOn(true)
            .externalOrAltEncoderVelocityAlwaysOn(true)
            .faultsAlwaysOn(true)
            .faultsPeriodMs(1000) // Updates once a second, faults don't need high update rate
            .iAccumulationAlwaysOn(true)
            .limitsPeriodMs(250) // Updates 4 times a second, PLEASE uncomment if there are limit switches attached to motor controller
            .motorTemperaturePeriodMs(1000) // Updates once a second, temperature doesn't need high update rate
            .primaryEncoderPositionAlwaysOn(true)
            .primaryEncoderVelocityAlwaysOn(true)
            .warningsAlwaysOn(true)
            .warningsPeriodMs(1000); // Updates once a second, warnings don't need high update rate

        motor.clearFaults();
        motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    @Override
    public void updateInputs(TurretIOInputs inputs) {
        inputs.data = new TurretIOData(
            motor.getLastError() == REVLibError.kOk,
            relativeEncoder.getPosition(),
            absoluteEncoder.getPosition(),
            relativeEncoder.getVelocity(),
            motor.getAppliedOutput() * motor.getBusVoltage(),
            motor.getOutputCurrent(),
            motor.getMotorTemperature()
        );
    }

    @Override
    public void reset() {
        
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
    public void runPosition(double positionRads, double feedforward) {
        controller.setSetpoint(positionRads, ControlType.kPosition, closedLoopSlot, feedforward);
    }

    @Override
    public void stop() {
        motor.stopMotor();
    }

    @Override
    public void setPID(double kP, double kI, double kD, int slot) {
        ClosedLoopSlot closedLoopSlot = switch (MathUtil.clamp(slot, 0, 3)) {
            case 0 -> ClosedLoopSlot.kSlot0;
            case 1 -> ClosedLoopSlot.kSlot1;
            case 2 -> ClosedLoopSlot.kSlot2;
            case 3 -> ClosedLoopSlot.kSlot3;
            default -> ClosedLoopSlot.kSlot0;
        };

        config.closedLoop.p(kP, closedLoopSlot);
        config.closedLoop.i(kI, closedLoopSlot);
        config.closedLoop.d(kD, closedLoopSlot);

        motor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    @Override
    public void setPIDSlot(int slot) {
        closedLoopSlot = switch (MathUtil.clamp(slot, 0, 3)) {
            case 0 -> ClosedLoopSlot.kSlot0;
            case 1 -> ClosedLoopSlot.kSlot1;
            case 2 -> ClosedLoopSlot.kSlot2;
            case 3 -> ClosedLoopSlot.kSlot3;
            default -> ClosedLoopSlot.kSlot0;
        };
    }

    @Override
    public void setBrakeMode(boolean brake) {
        config.idleMode(brake ? SparkMaxConfig.IdleMode.kBrake : SparkMaxConfig.IdleMode.kCoast);

        motor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    @Override
    public void setRelativeEncoderPosition(double encoderPosition) {
        relativeEncoder.setPosition(encoderPosition);
    }
}
