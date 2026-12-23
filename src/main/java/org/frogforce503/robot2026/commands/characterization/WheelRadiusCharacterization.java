package org.frogforce503.robot2026.commands.characterization;

import org.littletonrobotics.junction.Logger;
import org.frogforce503.robot2026.Robot;
import org.frogforce503.robot2026.subsystems.drive.Drive;

import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;

public class WheelRadiusCharacterization extends Command{
    private Drive drive;
    private SlewRateLimiter accelerationLimiter  = new SlewRateLimiter(0.05);
    private double gyroInitialRad = 0;
    private double wheelInitialRad = 0;
    private double drivebaseRadius;
    private double wheelRadius = 0;

    public WheelRadiusCharacterization(Drive drive) {
        this.drive = drive;
        this.drivebaseRadius = Robot.bot.getDriveHardware().driveBaseRadius();

        addRequirements(drive);
    }
    
    @Override
    public void initialize(){
        drive.autonRobotRelativeSpeeds(new ChassisSpeeds(0,0,0.01));
        Commands.waitSeconds(1);
        gyroInitialRad = drive.inputs.gyroAngle.getRadians();
        wheelInitialRad = drive.inputs.modulePositions[0];

    }


    @Override
    public void execute(){
        drive.autonRobotRelativeSpeeds(new ChassisSpeeds(0,0,accelerationLimiter.calculate(1)));
        double wheelRad = drive.inputs.modulePositions[0];
        

        double wheelDeltaRad = Math.abs(wheelRad - wheelInitialRad);
        double gyroDeltaRad = Math.abs(drive.inputs.gyroAngle.getRadians() - gyroInitialRad);

        wheelRadius = (drivebaseRadius*gyroDeltaRad)/wheelDeltaRad;
        Logger.recordOutput("Drive/Wheel Radius", Units.metersToInches(wheelRadius));
    }

    @Override
    public boolean isFinished(){
        return false;
    }

    @Override
    public void end(boolean interrupted){

    }
}
