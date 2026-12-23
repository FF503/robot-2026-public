package org.frogforce503.robot2026.subsystems.shooter;
import org.frogforce503.lib.logging.LoggedTracer;
import org.frogforce503.robot2026.subsystems.shooter.io.ShooterIO;
import org.frogforce503.robot2026.subsystems.shooter.io.ShooterIOInputsAutoLogged;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;

import com.revrobotics.spark.ClosedLoopSlot;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.wpilibj2.command.SubsystemBase;


public class Shooter extends SubsystemBase {

    //     // Constants
    // private ShooterHardware shooterHardware = Robot.bot.getShooterHardware();

        //IO instances
    private ShooterIO shooterIO;
    private ShooterIOInputsAutoLogged shooterInputs = new ShooterIOInputsAutoLogged();
    
    //variable 
    private double shooterSetpointVelocity = ShooterConstants.ZERO_RPM; //RPM 0
    public double shooterGoalVelocity = ShooterConstants.ZERO_RPM; //RPM 0
    // private SlewRateLimiter shooterRateLimiter = new SlewRateLimiter(Double.MAX_VALUE,);

     private LoggedNetworkBoolean shooterCoast = new LoggedNetworkBoolean("Shooter/Coast", true);
    
    // private boolean shouldRunVelocity = true;
    private boolean shooterAtGoal = false;
    private Debouncer shooterAtGoalFilter = new Debouncer(ShooterConstants.AT_GOAL_DEBOUNCE_TIME);
    // private LoggedIdleModeOverride shooterIdleModeOverride = new LoggedIdleModeOverride("Shooter", true); //default is coastMode

    //Constructor
    public Shooter(ShooterIO shooterIO) {
        this.shooterIO = shooterIO;
}
    
    @Override
    public void periodic() {
       LoggedTracer.reset();
        //IO inputs update
        shooterIO.updateInputs(shooterInputs);

        //logging for process
        Logger.processInputs("Shooter/Inputs", shooterInputs);

        // Create a trapezoidal profile to smoothly reach the goal state
        // shooterAtGoal = atVelocity(shooterGoalVelocity, shooterHardware.velocityToleranceRpm());
        shooterAtGoal = shooterAtGoalFilter.calculate(atVelocity(shooterGoalVelocity, ShooterConstants.SHOOTER_TOLERANCE));
    
        // Update slew rate limiter with the shooter's current velocity
        // accelerationLimiter.reset(shooterInputs.motorData[0].velocityRPM());
    

        setShooterBrakeMode(!shooterCoast.get());

        // Logging
        // Logger.recordOutput("Shooter/Closed Loop/Setpoint Velocity", shooterSetpointVelocity);
        Logger.recordOutput("Shooter/Closed Loop/Goal Velocity", shooterGoalVelocity);
        Logger.recordOutput("Shooter/At Goal", shooterAtGoal);
        Logger.recordOutput("Shooter/Current Command", getCurrentCommand() == null ? "None" : getCurrentCommand().getName());
        
        LoggedTracer.record("Shooter");
    }
    
    public void setShooterVelocity(double velocity) {
        shooterGoalVelocity = velocity;
        shooterIO.runVelocityRPM(velocity);
    }

    public void setShooterBrakeMode(boolean brake) {
        shooterIO.setBrakeMode(brake);
    }

    public double getShooterVelocity() {
        return shooterInputs.motorData[0].velocityRPM();
    }
    
    public void runPercentOutput(double percentOutput) {
        // shouldRunVelocity = false;
        shooterIO.runPercentOutput(percentOutput);
    }

    public void runVoltage(double voltage) {
        // shouldRunVelocity = false;
        shooterIO.runVoltage(voltage);
    }
    
    public void stop() {
        // this.shooterSetpointVelocity = 0.0;
        shooterGoalVelocity = 0.0;
        shooterIO.stop();
        
    }

    public boolean atVelocity(double targetRPM, double toleranceRPM) {
        double currentRPM = shooterInputs.motorData[0].velocityRPM();
        return Math.abs(currentRPM - targetRPM) <= toleranceRPM;
    }

    public boolean atGoal() {
        return shooterAtGoal;
    }

    public void setShooterPID(double kP, double kI, double kD, ClosedLoopSlot slot) {
        shooterIO.setPID(kP, kI, kD, slot);
    }

    public void setShooterFeedForward(double kV, ClosedLoopSlot slot) {
        shooterIO.setFeedForward(kV, slot);
    }

    // public void setMaxAcceleration(double maxAcceleration) {
    //     accelerationLimiter = new SlewRateLimiter(maxAcceleration);
    //     accelerationLimiter.reset(shooterInputs.motorData[0].velocityRPM());
    // }
    
}