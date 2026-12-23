package org.frogforce503.robot2026.subsystems.hood.io;

import org.frogforce503.robot2026.Robot;
import org.frogforce503.robot2026.hardware.subsystemhardware.HoodHardware;
import org.frogforce503.robot2026.subsystems.hood.HoodConstants;

import com.revrobotics.spark.SparkSim;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;

public class HoodIOSim extends HoodIOSpark {

    private SparkSim motorSim;
    private SingleJointedArmSim hoodSim;
    
    private final DCMotor motorModel = DCMotor.getNEO(1);
    private final double moi = 0.85; // kg * m^2
    private final double length = Units.inchesToMeters(13.0); 

    //conversion
    public HoodIOSim(){
        super(true);
        final HoodHardware hoodHardware = Robot.bot.getHoodHardware();
       
        this.motorSim = new SparkSim(super.getMotor(), motorModel);
        this.hoodSim = 
            new SingleJointedArmSim(
                motorModel,
                hoodHardware.mechanismRatio(),
                moi,
                length,
                hoodHardware.minAngle(),
                hoodHardware.maxAngle(),
                false,
                HoodConstants.START_ANGLE
           );

           motorSim.setPosition(HoodConstants.START_ANGLE);
           motorSim.setVelocity(0.0);
    }
          
    public void updateInputs(HoodIOInputs inputs) {
        double appliedVolts = motorSim.getAppliedOutput() * RobotController.getBatteryVoltage();
        
        // Apply physics
        hoodSim.setInputVoltage(appliedVolts);
        hoodSim.update(HoodConstants.kLoopPeriodSecs);

        // Update motor simulation
        motorSim.iterate(hoodSim.getVelocityRadPerSec(), RobotController.getBatteryVoltage(), HoodConstants.kLoopPeriodSecs);
        motorSim.setPosition(hoodSim.getAngleRads());
        motorSim.setVelocity(hoodSim.getVelocityRadPerSec());
        
        inputs.data =
            new HoodIOData(
                true,
                motorSim.getPosition(),
                motorSim.getVelocity(),
                appliedVolts,
                motorSim.getMotorCurrent(),
                24.0
            );
    }
}