package org.frogforce503.robot2026.commands.aiming;

import org.littletonrobotics.junction.LoggedRobot;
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
import edu.wpi.first.wpilibj2.command.Command;

public class AimAtHub extends Command {
    Supplier<Pose2d> robotPoseSupplier;
    Supplier<ChassisSpeeds> robotSpeedsSupplier;
    Vision vision;
    Turret turret;

    Translation2d fieldToTargetHub;

    public AimAtHub(
        Supplier<Pose2d> robotPoseSupplier, 
        Supplier<ChassisSpeeds> robotSpeedsSupplier, 
        Vision vision, 
        Turret turret
    ) {
        this.robotPoseSupplier = robotPoseSupplier;
        this.robotSpeedsSupplier = robotSpeedsSupplier;
        this.vision = vision;
        this.turret = turret;

        addRequirements(vision, turret);
    }
    
    @Override
    public void initialize() {
        vision.setDesiredAprilTagGoal(AprilTagGoal.SHOOTER_HUB_AIMING);
        fieldToTargetHub = getFieldToTargetHub();
    }

    @Override
    public void execute() {
        // Get useful data
        fieldToTargetHub = getFieldToTargetHub();
        Pose2d currentRobotPose = robotPoseSupplier.get();
        ChassisSpeeds currentRobotSpeeds = robotSpeedsSupplier.get();
        Rotation2d currentRobotToTurretAngle = Rotation2d.fromRadians(turret.getAngle());
        Transform3d robotToTurretBaseOffset = Robot.bot.getTurretHardware().robotToTurretBaseOffset();

        // Account for robot speeds
        Pose2d predictedRobotPose = currentRobotPose.exp(
            new Twist2d(
                currentRobotSpeeds.vxMetersPerSecond * LoggedRobot.defaultPeriodSecs,
                currentRobotSpeeds.vyMetersPerSecond * LoggedRobot.defaultPeriodSecs,
                currentRobotSpeeds.omegaRadiansPerSecond * LoggedRobot.defaultPeriodSecs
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
                fieldToTargetHub
        );

        turret.setGoal(targetRobotToTurretAngle.getRadians(), -robotSpeedsSupplier.get().omegaRadiansPerSecond); // counter robot's angular velocity to increase tracking accuracy
        
        Pose2d targetTurretPose = new Pose2d(
            predictedRobotPose.plus(robotToTurretOffset).getTranslation(),
            targetRobotToTurretAngle.plus(predictedRobotPose.getRotation())
        );

        Pose2d currentTurretPose = predictedRobotPose.plus(robotToTurretOffset);

        Logger.recordOutput(
            "Commands/AimAtHub/Target Hub Translation", 
            new Pose2d(fieldToTargetHub, new Rotation2d())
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

    private Rotation2d getTurretAimingAngle(
        Pose2d robotPose, 
        Pose2d turretPose, 
        Translation2d fieldToTarget
    ) {
        Translation2d fieldToTurret = turretPose.getTranslation(); 
        Translation2d turretToTargetHub = fieldToTargetHub.minus(fieldToTurret);

        Rotation2d targetFieldToTurretAngle = turretToTargetHub.getAngle();
        Rotation2d targetRobotToTurretAngle = targetFieldToTurretAngle.minus(robotPose.getRotation());

        return targetRobotToTurretAngle;
    }
}