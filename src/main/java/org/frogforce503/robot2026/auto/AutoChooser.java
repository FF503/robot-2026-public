package org.frogforce503.robot2026.auto;

import java.util.ArrayList;
import java.util.List;
import java.util.Set;

import org.frogforce503.robot2026.RobotStatus;
import org.frogforce503.robot2026.RobotStatus.AllianceColor;
import org.frogforce503.robot2026.commands.PathFinding;
import org.frogforce503.robot2026.commands.PathsOnTheFly;
import org.frogforce503.robot2026.fields.FieldConfig;
import org.frogforce503.robot2026.subsystems.drive.Drive;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;
import org.littletonrobotics.junction.networktables.LoggedNetworkString;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.FollowPathCommand;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.pathfinding.Pathfinding;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import lombok.Getter;

public class AutoChooser {
    private final LoggedDashboardChooser<String> autoChooser;
    private Command selectedAuto;
    private LoggedNetworkBoolean commit;
    @Getter private LoggedNetworkString autoName;

    private final PathFinding pathFinding;
    private final PathsOnTheFly pathsOnTheFly;
    private final Drive drive;
    private boolean canBail = false;

    //Custom wait time
    private final LoggedNetworkNumber waitingInput;
    private double waitSeconds = 0;
    
    public AutoChooser(Drive drive, PathsOnTheFly pathsOnTheFly, PathFinding pathFinding){
        this.autoChooser = new LoggedDashboardChooser<>("AutoChooser");
        this.waitingInput = new LoggedNetworkNumber("Custom Wait on the Fly", 0);
        addOptions();
        autoName = new LoggedNetworkString("Committed Auton","None");
        commit = new LoggedNetworkBoolean("Commit?", false);
        this.drive = drive;
        this.pathFinding = pathFinding;
        this.pathsOnTheFly = pathsOnTheFly;
    }

    public void periodic(){
        if(commit.get()){
            // selectedAuto = createAdjustableAuto(autoChooser.get());
            selectedAuto = AutoBuilder.buildAuto(autoChooser.get());
            this.waitSeconds = waitingInput.get();
            autoName.set(autoChooser.get());
            drawPathsOnField();
            commit.set(false);
        }
    }

    private Command createAdjustableAuto(String autoPath){
        Command modifiedAuto;
        if(autoPath.contains("Outpost")){
            PathPlannerAuto backupAuto = new PathPlannerAuto("Outpost Backup");
            modifiedAuto = Commands.sequence(
                new PathPlannerAuto(autoPath).until(
                    () -> !drive.withinAutonTolerance() &&
                    RobotStatus.getInstance().getAllianceColor() == AllianceColor.RED ? 
                        FieldConfig.getInstance().redHubCenter.getX() > drive.getPose().getX() :
                        FieldConfig.getInstance().blueHubCenter.getX() < drive.getPose().getX()
                ),
                pathsOnTheFly.driveToPose(backupAuto.getStartingPose()),
                backupAuto
            );

            Logger.recordOutput("AutoChooser/Pathfinding Target", backupAuto.getStartingPose());
        }else if(autoPath.contains("Depot")){
            PathPlannerAuto backupAuto = new PathPlannerAuto("Depot Backup");
            modifiedAuto = Commands.sequence(
                new PathPlannerAuto(autoPath).until(
                    () -> !drive.withinAutonTolerance() && canBail
                ),
                pathsOnTheFly.driveToPose(backupAuto.getStartingPose()),
                backupAuto
            );
        }else{
            modifiedAuto = new PathPlannerAuto(autoPath);
        }
        
        return modifiedAuto;
    }

    public Command useSelectedAuto(){
        if(autoChooser.get()!=null){
            return this.selectedAuto;
        }
        return Commands.none();
    }

    private void drawPathsOnField(){
        try{
                List<PathPlannerPath> paths = PathPlannerAuto.getPathGroupFromAutoFile(autoChooser.get());
                List<Pose2d> poses = new ArrayList<>();
                for(PathPlannerPath path: paths){
                    poses.addAll(path.getPathPoses());
                }
                drive.getField().getObject("Trajectory").setPoses(poses);
            }catch(Exception e){
                e.printStackTrace();
            }
    }

    private void addOptions(){
        //Outpost
        // autoChooser.addOption("Outpost Far", "Outpost Far");
        // autoChooser.addOption("Outpost Far 2", "Outpost Far 2");
        // autoChooser.addOption("Outpost Close", "Outpost Close");
        autoChooser.addOption("Outpost Close 2", "Outpost Close Angled 2");
        autoChooser.addOption("Outpost Close", "Outpost Close Angled");
        autoChooser.addOption("Outpost Far", "Outpost Far 3");
        autoChooser.addOption("Outpost Aggressive", "Outpost Far Aggressive");
        // autoChooser.addOption("Outpost Far 4", "Outpost Far 4");

        //Center
        autoChooser.addOption("Center Depot", "Center Depot");
        autoChooser.addOption("Center Baby", "Center Baby");
        // autoChooser.addOption("Center Depot + Climb", "Center Depot + Climb");
        
        //Depot
        // autoChooser.addOption("Depot Far", "Depot Far");
        // autoChooser.addOption("Depot Far 2", "Depot Far 2");
        // autoChooser.addOption("Depot Close", "Depot Close");
        // autoChooser.addOption("Depot Close 3", "Depot Close 3");
        autoChooser.addOption("Depot Close", "Depot Close Angled");
        autoChooser.addOption("Depot Close 2", "Depot Close Angled 2");
        autoChooser.addOption("Depot Far", "Depot Far 3");
        autoChooser.addOption("Depot Far Delayed", "Depot Far Delayed");
        autoChooser.addOption("Depot Close Delayed", "Depot Close Delayed");
        autoChooser.addOption("Depot Aggressive", "Depot Far Aggressive");
        // autoChooser.addOption("Depot Far Depot", "Depot Far Depot");
        // autoChooser.addOption("Depot Close Depot", "Depot Close Depot");
        // autoChooser.addOption("Depot Far 4", "Depot Far 4");
        // autoChooser.addOption("Depot Far Depot", "Depot Far Depot");
    }

    public Command warmUpCommand(){
        return FollowPathCommand.warmupCommand();
    }

    public void allowBail(){
        canBail = true;
        Logger.recordOutput("AutoChooser/Bail", canBail);
    }

    public Pose2d getNextStartingPathPoint(){
        List<Pose2d> poses = drive.getAutonPathAsPoses();
        return poses.get(poses.size()-1);
    }

    public Command autoChooserWait(){
        return Commands.defer(
            () -> Commands.waitSeconds(waitSeconds),
            Set.of()
        );
    }
}
