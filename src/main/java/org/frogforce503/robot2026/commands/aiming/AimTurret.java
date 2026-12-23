package org.frogforce503.robot2026.commands.aiming;

import org.littletonrobotics.junction.Logger;

import java.util.function.Supplier;

import org.frogforce503.robot2026.Robot;
import org.frogforce503.robot2026.RobotStatus;
import org.frogforce503.robot2026.RobotStatus.AllianceColor;
import org.frogforce503.robot2026.fields.FieldConfig;
import org.frogforce503.robot2026.subsystems.turret.Turret;
import org.frogforce503.robot2026.subsystems.vision.Vision;
import org.frogforce503.robot2026.subsystems.vision.VisionConstants.AprilTagGoal;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;

public class AimTurret extends Command {
    Supplier<Pose2d> robotPoseSupplier;
    Supplier<ChassisSpeeds> robotSpeedsSupplier;
    Supplier<Double> timeOfFlightSupplier; //For when we do shoot on the move
    Vision vision;
    Turret turret;

    private static double LOB_TARGET_TO_HUB_X = Units.feetToMeters(5);
    private static double LOB_TARGET_TO_HUB_Y = Units.feetToMeters(6);

    Translation2d fieldToTarget;

    public AimTurret(
        Supplier<Pose2d> robotPoseSupplier, 
        Supplier<ChassisSpeeds> robotSpeedsSupplier, 
        Supplier<Double> timeOfFlightSupplier, 
        Vision vision, 
        Turret turret
    ) {
        this.robotPoseSupplier = robotPoseSupplier;
        this.robotSpeedsSupplier = robotSpeedsSupplier;
        this.timeOfFlightSupplier = timeOfFlightSupplier;
        this.vision = vision;
        this.turret = turret;

        addRequirements(vision, turret);
    }
    
    @Override
    public void initialize() {
        if(isAtNeutralZone())
            vision.setDesiredAprilTagGoal(AprilTagGoal.GLOBAL_LOCALIZATION);
        else
            vision.setDesiredAprilTagGoal(AprilTagGoal.SHOOTER_HUB_AIMING);
            
        fieldToTarget = isAtNeutralZone() ? getFieldToNeutralZoneTarget() : getFieldToTargetHub();
    }

    @Override
    public void execute() {
        if(isAtNeutralZone())
            vision.setDesiredAprilTagGoal(AprilTagGoal.GLOBAL_LOCALIZATION);
        else
            vision.setDesiredAprilTagGoal(AprilTagGoal.SHOOTER_HUB_AIMING);

        // Get useful data
        fieldToTarget = isAtNeutralZone() ? getFieldToNeutralZoneTarget() : getFieldToTargetHub();
        Pose2d currentRobotPose = robotPoseSupplier.get();
        ChassisSpeeds currentRobotSpeeds = robotSpeedsSupplier.get();
        Rotation2d currentRobotToTurretAngle = Rotation2d.fromRadians(turret.getAngle());
        Transform3d robotToTurretBaseOffset = Robot.bot.getTurretHardware().robotToTurretBaseOffset();

        //TODO: Alter the predicted pose based on time of flight

        // Account for robot speeds
        Pose2d predictedRobotPose = currentRobotPose.exp(
            new Twist2d(
                currentRobotSpeeds.vxMetersPerSecond * timeOfFlightSupplier.get(),
                currentRobotSpeeds.vyMetersPerSecond * timeOfFlightSupplier.get(),
                currentRobotSpeeds.omegaRadiansPerSecond * timeOfFlightSupplier.get()
            )
        );

        // Calculate Pose of Turret
        Transform2d robotToTurretOffset = new Transform2d(
            robotToTurretBaseOffset.getTranslation().toTranslation2d(),
            currentRobotToTurretAngle
        );

        Pose2d predictedTurretPose = predictedRobotPose.plus(robotToTurretOffset);

        // Aim the Turret
        Rotation2d targetRobotToTurretAngle = getTurretAimingAngle(
                predictedRobotPose, 
                predictedTurretPose, 
                fieldToTarget
        );

        turret.setGoal(targetRobotToTurretAngle.getRadians(), -robotSpeedsSupplier.get().omegaRadiansPerSecond); // counter robot's angular velocity to increase tracking accuracy
        
        Pose2d targetTurretPose = new Pose2d(
            predictedRobotPose.plus(robotToTurretOffset).getTranslation(),
            targetRobotToTurretAngle.plus(predictedRobotPose.getRotation())
        );

        Pose2d currentTurretPose = predictedRobotPose.plus(robotToTurretOffset);

        Logger.recordOutput(
            "Commands/AimAtHub/Target Translation", 
            new Pose2d(fieldToTarget, new Rotation2d())
        );

        Logger.recordOutput(
            "Commands/AimAtHub/Target Turret Pose",
            targetTurretPose
        );
        
        Logger.recordOutput(
            "Commands/AimAtHub/Current Turret Pose", 
            currentTurretPose
        );
    }

    @Override
    public void end(boolean interrupted) {
        vision.setDesiredAprilTagGoal(AprilTagGoal.GLOBAL_LOCALIZATION);
    }

    @Override
    public boolean isFinished() {
        return false;
    }

    private Translation2d getFieldToTargetHub() {
        return RobotStatus.getInstance().getAllianceColor() == AllianceColor.RED ? 
            FieldConfig.getInstance().redHubCenter :
            FieldConfig.getInstance().blueHubCenter;
    }

    private Translation2d getFieldToNeutralZoneTarget() {
        // return RobotStatus.getInstance().getAllianceColor() == AllianceColor.RED ? 
        //     new Translation2d(FieldConfig.getInstance().redHubCenter.getX(),robotPoseSupplier.get().getY()) :
        //     new Translation2d(FieldConfig.getInstance().blueHubCenter.getX(),robotPoseSupplier.get().getY());

        return RobotStatus.getInstance().getAllianceColor() == AllianceColor.RED ? 
            new Translation2d(
                FieldConfig.getInstance().redHubCenter.getX() + LOB_TARGET_TO_HUB_X,
                isAtLeftSide() ?
                    FieldConfig.getInstance().redHubCenter.getY() - LOB_TARGET_TO_HUB_Y :
                    FieldConfig.getInstance().redHubCenter.getY() + LOB_TARGET_TO_HUB_Y
            ) :
            new Translation2d(
                FieldConfig.getInstance().blueHubCenter.getX() - LOB_TARGET_TO_HUB_X,
                isAtLeftSide() ?
                    FieldConfig.getInstance().redHubCenter.getY() + LOB_TARGET_TO_HUB_Y :
                    FieldConfig.getInstance().redHubCenter.getY() - LOB_TARGET_TO_HUB_Y
            ) 
        ;
    }

    private Rotation2d getTurretAimingAngle(
        Pose2d robotPose, 
        Pose2d turretPose, 
        Translation2d fieldToTarget
    ) {
        Translation2d fieldToTurret = turretPose.getTranslation(); 
        Translation2d turretToTargetHub = fieldToTarget.minus(fieldToTurret);

        Rotation2d targetFieldToTurretAngle = turretToTargetHub.getAngle();
        Rotation2d targetRobotToTurretAngle = targetFieldToTurretAngle.minus(robotPose.getRotation());

        return targetRobotToTurretAngle;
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
}