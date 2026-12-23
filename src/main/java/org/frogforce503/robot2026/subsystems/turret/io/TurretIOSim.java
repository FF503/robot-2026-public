package org.frogforce503.robot2026.subsystems.turret.io;

import org.frogforce503.robot2026.Robot;
import org.frogforce503.robot2026.hardware.subsystemhardware.TurretHardware;
import org.frogforce503.robot2026.subsystems.turret.TurretConstants;
import org.littletonrobotics.junction.LoggedRobot;

import com.revrobotics.sim.SparkMaxSim;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

public class TurretIOSim extends TurretIOSpark {
    private SparkMaxSim motorSim;
    private DCMotorSim turretSim;
    private TurretHardware turretHardware = Robot.bot.getTurretHardware();

    private final DCMotor motorModel = DCMotor.getNEO(1);
    private final double moi = 0.001;

    public TurretIOSim() {
        super();
        motorSim = new SparkMaxSim(getMotor(), motorModel);

        turretSim = new DCMotorSim(
            LinearSystemId.createDCMotorSystem(motorModel, moi, turretHardware.mechanismRatio()),
            motorModel
        );

        motorSim.setPosition(TurretConstants.FACING_LEFT);
        motorSim.setVelocity(0);
    }

    @Override
    public void updateInputs(TurretIOInputs inputs) {
        double appliedVolts = motorSim.getAppliedOutput() * RobotController.getBatteryVoltage();
        
        // Apply physics
        turretSim.setInputVoltage(appliedVolts);
        turretSim.update(LoggedRobot.defaultPeriodSecs);

        // Update motor simulation
        motorSim.iterate(turretSim.getAngularVelocityRadPerSec(), RobotController.getBatteryVoltage(), LoggedRobot.defaultPeriodSecs);
        motorSim.setPosition(turretSim.getAngularPositionRad());
        motorSim.getAbsoluteEncoderSim().setPosition(turretSim.getAngularPositionRad());
        motorSim.setVelocity(turretSim.getAngularVelocityRadPerSec());

        inputs.data =
            new TurretIOData(
                true,
                motorSim.getPosition(),
                motorSim.getAbsoluteEncoderSim().getPosition(),
                motorSim.getVelocity(),
                appliedVolts,
                turretSim.getCurrentDrawAmps(),
                24.0);
    }
}
