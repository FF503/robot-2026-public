package org.frogforce503.robot2026.subsystems.intake.pivotIO;

import org.frogforce503.robot2026.subsystems.intake.IntakeConstants;
import org.littletonrobotics.junction.LoggedRobot;

import com.revrobotics.spark.SparkSim;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;

public class IntakePivotIOSim extends IntakePivotIOSpark{
    private final SparkSim motorSim;
    private final SingleJointedArmSim pivotSim;

    private final DCMotor motorModel = DCMotor.getNEO(1);
    private final double length = Units.inchesToMeters(14.75);
    private final double moi = 0.62; // kg * m^2


    public IntakePivotIOSim() {
        super(false);
        this.motorSim = new SparkSim(super.getMotor(), motorModel);
        this.pivotSim = new SingleJointedArmSim(motorModel, length, length, length, length, moi, false, length);

        motorSim.setPosition(IntakeConstants.PIVOT_INTAKE);
        motorSim.setVelocity(0.0);
    }

    @Override
    public void updateInputs(IntakePivotIOInputs inputs) {
        double appliedVolts = motorSim.getAppliedOutput() * RobotController.getBatteryVoltage();
        
        // Apply physics
        pivotSim.setInputVoltage(appliedVolts);
        pivotSim.update(LoggedRobot.defaultPeriodSecs);

        // Update motor simulation
        motorSim.iterate(pivotSim.getVelocityRadPerSec(), RobotController.getBatteryVoltage(), LoggedRobot.defaultPeriodSecs);
        motorSim.setPosition(pivotSim.getAngleRads());
        motorSim.setVelocity(pivotSim.getVelocityRadPerSec());

        inputs.data =
            new IntakePivotIOData(
                true,
                motorSim.getPosition(),
                motorSim.getVelocity(),
                appliedVolts,
                motorSim.getMotorCurrent(),
                0.0);
    } 
}
