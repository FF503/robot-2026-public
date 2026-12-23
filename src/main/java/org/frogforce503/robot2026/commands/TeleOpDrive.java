package org.frogforce503.robot2026.commands;

import org.frogforce503.robot2026.Robot;
import org.frogforce503.robot2026.subsystems.drive.Drive;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;

public class TeleOpDrive extends Command{
    private Drive drive;
    private CommandXboxController driver;
    private double maxLinearSpeed;
    private double maxRotationalSpeed;
    private double deadband = Robot.bot.getDriveHardware().joystickDeadband();

    private double fieldInversion;

    public TeleOpDrive(Drive drive, CommandXboxController xboxController) {
        this.drive = drive;
        this.driver = xboxController;
        this.maxLinearSpeed = Robot.bot.getDriveHardware().maxSpeed();
        this.maxRotationalSpeed = Robot.bot.getDriveHardware().maxRotSpeed();

        addRequirements(drive);

        this.fieldInversion = DriverStation.getAlliance().get() == DriverStation.Alliance.Red ? 1: -1;
    }
    
    @Override
    public void initialize(){

    }

    @Override
    public void execute(){

        //Apply joystick layer
        double driverX = MathUtil.applyDeadband(this.fieldInversion*driver.getLeftY(),deadband);
        double driverY = MathUtil.applyDeadband(this.fieldInversion*driver.getLeftX(),deadband);
        double driverOmega = MathUtil.applyDeadband(-driver.getRightX(),deadband);

        //Calculate target vector
        double linearMagnitude = Math.pow(Math.hypot(driverX, driverY),2);
        Rotation2d linearDirection = new Rotation2d(Math.atan2(driverY, driverX));

        double omega = MathUtil.copyDirectionPow(driverOmega, 2);
        
        Translation2d translationalVector = new Translation2d(linearMagnitude * maxLinearSpeed, linearDirection);

        Rotation2d rotationalValue = new Rotation2d(omega);    
        
        //Final speeds
        ChassisSpeeds speeds = new ChassisSpeeds(translationalVector.getX(),translationalVector.getY(), rotationalValue.getRadians()*maxRotationalSpeed);


        //Apply speeds
        if(driverX == 0 && driverY == 0 && driverOmega == 0){
            drive.brake();
        }else{
            drive.driveFieldCentric(speeds);
        }
        
    }

    @Override
    public boolean isFinished(){
        return false;
    }

    @Override
    public void end(boolean interrupted){

    }
}
