package org.frogforce503.robot2026.subsystems.intake.rollerIO;


import org.frogforce503.robot2026.Robot;
import org.frogforce503.robot2026.hardware.subsystemhardware.IntakeHardware;
import org.frogforce503.robot2026.subsystems.intake.IntakeConstants;
import org.littletonrobotics.junction.LoggedRobot;

import com.revrobotics.spark.SparkSim;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;

public class IntakeRollerIOSim extends IntakeRollerIOSpark {
    // Control
    private final SparkSim motorSim;
    private final FlywheelSim physicsSim;
    
    // Constants
    private final DCMotor motorModel = DCMotor.getNEO(1);
    private final double moi = 0.001;

    public IntakeRollerIOSim() {
        super(false);
        final IntakeHardware rollerConfig = Robot.bot.getIntakeHardware();

        motorSim = new SparkSim(super.getMotorLeader(), motorModel);
        physicsSim =
            new FlywheelSim(
                LinearSystemId.createFlywheelSystem(motorModel, moi, rollerConfig.rollerMechanismRatio()),
                motorModel);

        // Sync physics and motor sim positions
        motorSim.setVelocity(IntakeConstants.PIVOT_INTAKE);
    }

    @Override
    public void updateInputs(IntakeRollerIOInputs inputs) {
        double appliedVolts = motorSim.getAppliedOutput() * RobotController.getBatteryVoltage();
        
        // Apply physics
        physicsSim.setInputVoltage(appliedVolts);
        physicsSim.update(LoggedRobot.defaultPeriodSecs);

        // Update motor simulation
        motorSim.iterate(physicsSim.getAngularVelocityRadPerSec(), RobotController.getBatteryVoltage(), LoggedRobot.defaultPeriodSecs);
        motorSim.setVelocity(physicsSim.getAngularVelocityRadPerSec());
        
        inputs.leaderData =
            new IntakeRollerIOData(
                true,
                motorSim.getVelocity(),
                motorSim.getMotorCurrent(),
                motorSim.getAppliedOutput() * motorSim.getBusVoltage(), 
                23.0 // Placeholder for temperature
                );

    }
}