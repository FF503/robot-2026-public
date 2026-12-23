package org.frogforce503.robot2026.subsystems.shooter.io;

import org.frogforce503.robot2026.Robot;
import org.frogforce503.robot2026.hardware.subsystemhardware.ShooterHardware;
import org.littletonrobotics.junction.LoggedRobot;

import com.revrobotics.spark.SparkSim;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;

import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;

public class ShooterIOSim extends ShooterIOSpark {

    private SparkSim motorSimLeader;
    private SparkSim[] motorSimFollowers; 
    private ShooterHardware shooterHardware = Robot.bot.getShooterHardware(); 
    private FlywheelSim shooterSim; 

    // Flywheel parameters
    private final DCMotor motorModel = DCMotor.getNEO(2);
    private final double momentOfInertia = 0.004; // kg * m^2

    public ShooterIOSim() {
        super(false);
        motorSimLeader = new SparkSim(super.getMotorLeader(), motorModel);
        motorSimFollowers = new SparkSim[super.getMotorFollowers().length];
        
        //all followers configured
        for (int i = 0; i < motorSimFollowers.length; i++) {
             motorSimFollowers[i] = new SparkSim(super.getMotorFollowers()[i], motorModel);
        } 

        // FlywheelSim constructor: (DCMotor motor, double gearing, double jKgMetersSquared)
        shooterSim = new FlywheelSim(
            LinearSystemId.createFlywheelSystem(
                motorModel,
                momentOfInertia,
                shooterHardware.mechanismRatio()
            ),
            motorModel,
            shooterHardware.mechanismRatio()
        );

        motorSimLeader.setVelocity(0);
        for (int i = 0; i < motorSimFollowers.length; i++) {
            motorSimFollowers[i].setVelocity(0);
        } 
    }

        @Override
    public void updateInputs(ShooterIOInputs inputs) {
        // Get voltage being applied to motor
        double appliedVolts = motorSimLeader.getAppliedOutput() * RobotController.getBatteryVoltage();
        // Update physics simulation
        shooterSim.setInputVoltage(appliedVolts);
        shooterSim.update(LoggedRobot.defaultPeriodSecs);
        double velocityRPM = shooterSim.getAngularVelocityRadPerSec(); 

        // Update motor simulation state
        motorSimLeader.iterate(
            velocityRPM, 
            RobotController.getBatteryVoltage(), 
            LoggedRobot.defaultPeriodSecs
        );

        for (int i = 0; i < motorSimFollowers.length; i++) {
            motorSimFollowers[i].iterate(
                velocityRPM,
                RobotController.getBatteryVoltage(),
                LoggedRobot.defaultPeriodSecs
            );
        }

        velocityRPM = velocityRPM * (60.0 / (2 * Math.PI)); // Convert rad/s to RPM
        double currentAmps = shooterSim.getCurrentDrawAmps();
        // Update inputs with simulated values
        inputs.motorData[0] = new ShooterIOData(
            true, 
            velocityRPM,
            currentAmps / 2, 
            appliedVolts, 
            24.0 
        ); 

        inputs.motorData[1] = new ShooterIOData(
        true, 
        velocityRPM,
        currentAmps / 2, 
        appliedVolts, 
        24.0 

        );
    }
}
