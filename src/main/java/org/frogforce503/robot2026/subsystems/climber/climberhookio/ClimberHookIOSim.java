package org.frogforce503.robot2026.subsystems.climber.climberhookio;

import org.frogforce503.robot2026.Robot;
import org.frogforce503.robot2026.hardware.subsystemhardware.ClimberHardware;
import org.frogforce503.robot2026.subsystems.climber.ClimberConstants;
import org.littletonrobotics.junction.LoggedRobot;

import com.revrobotics.sim.SparkMaxSim;
import com.revrobotics.spark.SparkMax;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;

public class ClimberHookIOSim extends ClimberHookIOSpark{

     // Control
    private final SparkMaxSim motorSim;
    private final ElevatorSim hookSim;

    // Constants
    private final DCMotor motorModel = DCMotor.getNEO(1);
    private final double simCarriageMass = Units.lbsToKilograms(16.895); // from CAD (Climber carriage (6.423 lb) + shoulder (3.000 lb) + arm (2.229 lb) + gripper (5.243 lb))

    public ClimberHookIOSim(){
        super(true);
        SparkMax motor = (SparkMax) getMotor();
        this.motorSim = new SparkMaxSim(motor, motorModel);
        final ClimberHardware climberHardware = Robot.bot.getClimberHardware();
        hookSim = new ElevatorSim(
            motorModel,
            climberHardware.hookMechanismRatio(),
            simCarriageMass,
            Units.inchesToMeters(climberHardware.hookMaxVelocity()), //this is wrong but it doesn't matter
            climberHardware.minHeight(),
            climberHardware.maxHeight(),
            true,
            ClimberConstants.HOOK_ZERO_HEIGHT
        );

        // Sync physics and motor sim positions
        motorSim.setPosition(ClimberConstants.HOOK_ZERO_HEIGHT);
        motorSim.setVelocity(0.0);
    }

    @Override
    public void updateInputs(ClimberHookIOInputs inputs) {
    double appliedVolts = motorSim.getAppliedOutput() * RobotController.getBatteryVoltage();
        
        // Apply physics
        hookSim.setInputVoltage(appliedVolts);
        hookSim.update(LoggedRobot.defaultPeriodSecs);

        // Update motor simulation
        motorSim.iterate(hookSim.getVelocityMetersPerSecond(), RobotController.getBatteryVoltage(), LoggedRobot.defaultPeriodSecs);
        motorSim.setPosition(hookSim.getPositionMeters());
        motorSim.setVelocity(hookSim.getVelocityMetersPerSecond());

        inputs.data =
            new ClimberHookIOData(
                true,
                motorSim.getRelativeEncoderSim().getPosition(),
                motorSim.getRelativeEncoderSim().getVelocity(),
                appliedVolts,
                motorSim.getMotorCurrent(),
                24.0,
                motorSim.getPosition() == 0);
    }
}
