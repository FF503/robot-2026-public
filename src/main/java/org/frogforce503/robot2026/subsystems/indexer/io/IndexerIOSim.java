package org.frogforce503.robot2026.subsystems.indexer.io;

import org.frogforce503.robot2026.subsystems.indexer.IndexerConstants;

import com.revrobotics.spark.SparkSim;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;

public class IndexerIOSim extends IndexerIOSpark {
    // Control
    private final SparkSim motorSim;
    private final FlywheelSim physicsSim;
    
    // Constants
    private final DCMotor motorModel = DCMotor.getNEO(1);
    private final double moi = 0.001;

    public IndexerIOSim(boolean isSparkFlex, boolean isCarWash) {
        super(isSparkFlex, isCarWash);

        motorSim = new SparkSim(super.getMotor(), motorModel);
        
        physicsSim =
            new FlywheelSim(
                LinearSystemId.createFlywheelSystem(motorModel, moi, super.indexerHardware.mechanismRatio()),
                motorModel);

        // Sync physics and motor sim positions
        motorSim.setVelocity(IndexerConstants.ZERO);
    }

    @Override
    public void updateInputs(IndexerIOInputs inputs) {
        double appliedVolts = motorSim.getAppliedOutput() * RobotController.getBatteryVoltage();
        
        // Apply physics
        physicsSim.setInputVoltage(appliedVolts);
        physicsSim.update(IndexerConstants.kLoopPeriodSecs);

        // Update motor simulation  
        motorSim.iterate(physicsSim.getAngularVelocityRadPerSec(), RobotController.getBatteryVoltage(), IndexerConstants.kLoopPeriodSecs);
        motorSim.setVelocity(physicsSim.getAngularVelocityRadPerSec());

    //   fastLaneSim.iterate(physicsSim.getAngularVelocityRadPerSec(), RobotController.getBatteryVoltage(), IndexerConstants.kLoopPeriodSecs);
    //   fastLaneSim.setVelocity(physicsSim.getAngularVelocityRadPerSec());
        inputs.data =
            new IndexerIOData(
                true,
                motorSim.getVelocity(),
                appliedVolts,
                motorSim.getMotorCurrent(),
                24.0);
        
    }
}
