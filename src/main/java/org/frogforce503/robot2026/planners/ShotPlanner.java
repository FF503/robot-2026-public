package org.frogforce503.robot2026.planners;
import java.util.function.Supplier;

import org.frogforce503.robot2026.RobotStatus;
import org.frogforce503.robot2026.RobotStatus.AllianceColor;
import org.frogforce503.robot2026.fields.FieldConfig;
import org.frogforce503.robot2026.subsystems.hood.Hood;
import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;

public class ShotPlanner {
    Supplier<Pose2d> robotPoseSupplier;

    Translation2d fieldToHub;

    private final InterpolatingDoubleTreeMap hoodPositionPlanner = new InterpolatingDoubleTreeMap();
    private final InterpolatingDoubleTreeMap timeOfFlightPlanner = new InterpolatingDoubleTreeMap();
    private final InterpolatingDoubleTreeMap lobHoodPlanner = new InterpolatingDoubleTreeMap();
    private final InterpolatingDoubleTreeMap lobShooterPlanner = new InterpolatingDoubleTreeMap();
    private final InterpolatingDoubleTreeMap shooterVelocityPlanner = new InterpolatingDoubleTreeMap();
    // private final InterpolatingDoubleTreeMap hoodLobPlanner = new InterpolatingDoubleTreeMap();
    // private final InterpolatingDoubleTreeMap shooterLobPlanner = new InterpolatingDoubleTreeMap();


    //Data to map on interpolation for hood (Distance (m) vs angle(degrees))
    private final double[][] hoodPositionHubMap = new double[][]{  
        {1.41, 0.0},
        {1.7, 0.0},
        {2.0, 0.0},
        {2.31, 1.0},
        {2.61, 2.0},
        {2.91, 5.0},
        {3.2, 7.0},
        {3.5, 9.0},
        {3.8, 10.0},
        {4.1, 11.0},
        {4.4, 11.0},
        {4.7, 12.0},
        {5.17,13.0},
    };

    //Data to map distance to shooter (Distance (m) vs  velocity (RPM))
    private final double[][] shooterVelHubMap = new double[][]{
        {1.41, 2500.0},
        {1.7, 2550.0},
        {2.0, 2600.0},
        {2.31, 2650.0},
        {2.61, 2750.0},
        {2.91, 2800.0},
        {3.2, 2850.0},
        {3.5, 2950.0},
        {3.8, 3050.0},
        {4.1, 3150.0},
        {4.4, 3250.0},
        {4.7, 3250.0},
        {5.17, 3400.0},
    };

    // {1.679121096913558,0.0},{1.8900275540927078,1.0},{2.2164647919076725,2.0},
    // {1.679121096913558,2300.0},{1.8900275540927078,2450.0},{2.2164647919076725,2500.0},

    //Data to map on interpolation for tof
    private final double[][] timeOfFlightHubMap = new double[][]{
        {0.0,0.0}
    };

    private final double[][] lobShooterMap = new double[][]{
        {3.00,2000.0},
        {4.6,3000.0},
        {7.2,4000.0}
    };

    private final double[][] lobHoodMap = new double[][]{
        {3.00,17.0},
        {4.6,18.0},
        {7.2,19.0}
    };

    public ShotPlanner(Supplier<Pose2d> robotPoseSupplier){
        this.robotPoseSupplier = robotPoseSupplier;

        this.fieldToHub = RobotStatus.getInstance().getAllianceColor() == AllianceColor.RED ? 
            FieldConfig.getInstance().redHubCenter :
            FieldConfig.getInstance().blueHubCenter;
        
        Logger.recordOutput("Shot Map/Field to Hub", new Pose2d(fieldToHub, Rotation2d.kZero));
        
        initMap(hoodPositionHubMap, hoodPositionPlanner);
        initMap(shooterVelHubMap, shooterVelocityPlanner);
        initMap(timeOfFlightHubMap, timeOfFlightPlanner);
        initMap(lobHoodMap, lobHoodPlanner);
        initMap(lobShooterMap, lobShooterPlanner);
    }

    private void initMap(double[][] map, InterpolatingDoubleTreeMap planner){
        for(int i = 0; i<map.length;i++){
            planner.put(map[i][0],map[i][1]);
        }
    }

    public double getDistanceToTarget(){
        if (isAtNeutralZone()) {
            this.fieldToHub =  RobotStatus.getInstance().getAllianceColor() == AllianceColor.RED ? 
                (isAtLeftSide() ? FieldConfig.getInstance().redLeftLobTarget : FieldConfig.getInstance().redRightLobTarget) :
                (isAtLeftSide() ? FieldConfig.getInstance().blueLeftLobTarget : FieldConfig.getInstance().blueRightLobTarget);
        } else {
            this.fieldToHub = RobotStatus.getInstance().getAllianceColor() == AllianceColor.RED ? 
                FieldConfig.getInstance().redHubCenter :
                FieldConfig.getInstance().blueHubCenter;
        }

        Pose2d robotPose = robotPoseSupplier.get();

        double distToTarget = Math.hypot(
            Math.abs(robotPose.getX() - fieldToHub.getX()),
            Math.abs(robotPose.getY() - fieldToHub.getY())
        );

        Logger.recordOutput("Shot Map/Distance to Target", distToTarget);

        return distToTarget;
    }

    public double getDistanceToSide(){
        double distToSide = Math.abs(robotPoseSupplier.get().getX() - fieldToHub.getX());
        Logger.recordOutput("Shot Map/Distance to Side", distToSide);
        return distToSide;
    }

    private boolean isAtNeutralZone(){
        return RobotStatus.getInstance().getAllianceColor() == AllianceColor.RED ? 
            FieldConfig.getInstance().redHubCenter.getX() > robotPoseSupplier.get().getX() :
            FieldConfig.getInstance().blueHubCenter.getX() < robotPoseSupplier.get().getX();
    }

    private boolean isAtLeftSide(){
        return RobotStatus.getInstance().getAllianceColor() == AllianceColor.RED ? 
            FieldConfig.getInstance().redHubCenter.getY() > robotPoseSupplier.get().getY() :
            FieldConfig.getInstance().blueHubCenter.getY() < robotPoseSupplier.get().getY();
    }

    public double getHoodShootingAngle(){
        if (isAtNeutralZone()) {
            return lobHoodPlanner.get(getDistanceToTarget());
        } else {
            return hoodPositionPlanner.get(getDistanceToTarget());
        }
    }

    public double getTimeOfFlight(){
        return timeOfFlightPlanner.get(getDistanceToTarget());
    }

    public double getShooterSpeed(){
        if (isAtNeutralZone()) {
            return lobShooterPlanner.get(getDistanceToTarget());
        } else {
            return shooterVelocityPlanner.get(getDistanceToTarget());
        }
    }
}
