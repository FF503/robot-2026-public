package org.frogforce503.robot2026.commands.characterization;
import org.frogforce503.robot2026.subsystems.hood.Hood;
import org.frogforce503.robot2026.subsystems.drive.Drive;
import org.frogforce503.robot2026.subsystems.shooter.Shooter;
import org.frogforce503.robot2026.RobotStatus;
import org.frogforce503.robot2026.RobotStatus.AllianceColor;
import org.frogforce503.robot2026.fields.FieldConfig;
import org.littletonrobotics.junction.Logger;

import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;

public class ShotMapTuner extends Command {

    private LoggedNetworkNumber shooterVelocity = new LoggedNetworkNumber("Shot Map Tuning/Shooter Velocity", 0);
    private LoggedNetworkNumber hoodPosition = new LoggedNetworkNumber("Shot Map Tuning/Hood Position", 0);

    private LoggedNetworkBoolean run = new LoggedNetworkBoolean("Shot Map Tuning/Run",false);
    private LoggedNetworkBoolean save = new LoggedNetworkBoolean("Shot Map Tuning/Save",false);
    private LoggedNetworkBoolean print = new LoggedNetworkBoolean("Shot Map Tuning/Print",false);

    private Hood hood;
    private Shooter shooter;
    private Drive drive;
    

    private Translation2d fieldToHub;

    private String hoodPositionFormatted = "";
    private String shooterVelocityFormatted = "";

    public ShotMapTuner(Drive drive, Hood hood, Shooter shooter){
        this.hood = hood;
        this.shooter = shooter;
        this.drive = drive;

        this.fieldToHub = RobotStatus.getInstance().getAllianceColor() == AllianceColor.RED ? 
            FieldConfig.getInstance().redHubCenter :
            FieldConfig.getInstance().blueHubCenter;
    }

    @Override
    public void initialize() {

    }

    @Override
    public void execute() {
        double distanceToTarget = Math.hypot(
            Math.abs(drive.getPose().getX() - fieldToHub.getX()),
            Math.abs(drive.getPose().getY() - fieldToHub.getY())
        );

        if(isAtNeutralZone()){
            Translation2d lobTarget = getFieldToNeutralZoneTarget();
            distanceToTarget = Math.hypot(
                Math.abs(drive.getPose().getX() - lobTarget.getX()),
                Math.abs(drive.getPose().getY() - lobTarget.getY())
            );
        }

        Logger.recordOutput("Shot Map Tuning/Distance to Hub", distanceToTarget);

        if(run.get()){
            // used for shooter velocity
            shooter.setShooterVelocity(shooterVelocity.get());

            // used for hood angle
            hood.setAngle(hoodPosition.get());

            run.set(false);
        }

        if(save.get()){
            // used for shooterPositionHubMap
            shooterVelocityFormatted += "{" + distanceToTarget + "," + shooterVelocity.get() + "},";

            // used for hoodPositionHubMap
            hoodPositionFormatted += "{" + distanceToTarget + "," + hoodPosition.get() + "},";
            
            save.set(false);
        }

        if(print.get()){
            System.out.print("Hood Samples:\n"+ hoodPositionFormatted + "\n\n");
            System.out.print("Shooter Samples:\n"+ shooterVelocityFormatted + "\n\n");
            Logger.recordOutput("Hood Position Formatted", hoodPositionFormatted);
            Logger.recordOutput("Shooter Position Formatted", shooterVelocityFormatted);
            print.set(false);
        }
    }

    @Override
    public boolean isFinished(){
        return false;
    }

    @Override
    public void end(boolean interrupted){
        
    }

    private boolean isAtNeutralZone(){
        return RobotStatus.getInstance().getAllianceColor() == AllianceColor.RED ? 
            FieldConfig.getInstance().redHubCenter.getX() > drive.getPose().getX() :
            FieldConfig.getInstance().blueHubCenter.getX() < drive.getPose().getX();
    }

    private Translation2d getFieldToNeutralZoneTarget() {
        return RobotStatus.getInstance().getAllianceColor() == AllianceColor.RED ? 
            (isAtLeftSide() ? FieldConfig.getInstance().redLeftLobTarget : FieldConfig.getInstance().redRightLobTarget) :
            (isAtLeftSide() ? FieldConfig.getInstance().blueLeftLobTarget : FieldConfig.getInstance().blueRightLobTarget);
    }

    private boolean isAtLeftSide(){
        return RobotStatus.getInstance().getAllianceColor() == AllianceColor.RED ? 
            FieldConfig.getInstance().redHubCenter.getY() > drive.getPose().getY() :
            FieldConfig.getInstance().blueHubCenter.getY() < drive.getPose().getY();
    }
}
