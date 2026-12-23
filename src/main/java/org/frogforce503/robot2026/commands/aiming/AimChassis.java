package org.frogforce503.robot2026.commands.aiming;

import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;


import org.frogforce503.robot2026.Robot;
import org.frogforce503.robot2026.RobotStatus;
import org.frogforce503.robot2026.RobotStatus.AllianceColor;
import org.frogforce503.robot2026.commands.TeleOpCommands;
import org.frogforce503.robot2026.fields.FieldConfig;
import org.frogforce503.robot2026.subsystems.drive.Drive;
import org.frogforce503.robot2026.subsystems.vision.Vision;
import org.frogforce503.robot2026.subsystems.vision.VisionConstants.AprilTagGoal;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;

public class AimChassis extends Command {
    Drive drive;
    Vision vision;

    CommandXboxController driver;
    private double maxLinearSpeed;
    private double deadband = Robot.bot.getDriveHardware().joystickDeadband();
    private double fieldInversion;

    // private final Rotation2d LOB_DIRECTION;
    private final Rotation2d offsetRotation;

    private final double shooterOffset;
    private int iterations = 0;
    private final double OSCILLATION_ANGLE = 10;
    private int oscillationTiming = 0;

    Translation2d fieldToTarget;

    public AimChassis(
        Drive drive,
        Vision vision,
        CommandXboxController driver,
        TeleOpCommands teleOpCommands,
        Rotation2d offsetRotation
    ) {
        this.drive = drive;
        this.vision = vision;
        this.driver = driver;
        
        this.maxLinearSpeed = Robot.bot.getDriveHardware().maxSpeed();
        this.fieldInversion = DriverStation.getAlliance().get() == DriverStation.Alliance.Red ? 1: -1;
        // this.LOB_DIRECTION = RobotStatus.getInstance().getAllianceColor() == AllianceColor.RED ? Rotation2d.k180deg: Rotation2d.kZero;
        this.offsetRotation = offsetRotation;
        //We already account for the side offset, this is the distance from the center of the robot frm the center of the shooter
        this.shooterOffset = Robot.bot.getShooterHardware().shooterOffset();

        addRequirements(drive, vision);
    }
    
    @Override
    public void initialize() {
        drive.isAiming = true;
        fieldToTarget = isAtNeutralZone() ? getFieldToNeutralZoneTarget() : getFieldToTargetHub();
    }

    @Override
    public void execute() {
        this.fieldInversion = DriverStation.getAlliance().get() == DriverStation.Alliance.Red ? 1: -1;
        
        // Get useful data
        fieldToTarget = isAtNeutralZone() ? getFieldToNeutralZoneTarget() : getFieldToTargetHub();
        Pose2d currentRobotPose = drive.getPose();
        ChassisSpeeds currentRobotSpeeds = drive.inputs.Speeds;

        //TODO: Alter the predicted pose based on robot speeds and time of flight

        // Account for robot speeds
        Pose2d predictedRobotPose = currentRobotPose.exp(
            new Twist2d(
                currentRobotSpeeds.vxMetersPerSecond * LoggedRobot.defaultPeriodSecs,
                currentRobotSpeeds.vyMetersPerSecond * LoggedRobot.defaultPeriodSecs,
                currentRobotSpeeds.omegaRadiansPerSecond * LoggedRobot.defaultPeriodSecs
            )
        );

        double driverX = MathUtil.applyDeadband(this.fieldInversion*driver.getLeftY(),deadband);
        double driverY = MathUtil.applyDeadband(this.fieldInversion*driver.getLeftX(),deadband);

        //Apply joystick layer

        double linearMagnitude = Math.pow(Math.hypot(driverX, driverY),2);
        Rotation2d linearDirection = new Rotation2d(Math.atan2(driverY, driverX));
        
        Translation2d translationalVector = new Translation2d(linearMagnitude * maxLinearSpeed, linearDirection);

        ChassisSpeeds speeds = new ChassisSpeeds(translationalVector.getX(),translationalVector.getY(), 0);

        Rotation2d rotationalValue = getAimingAngle(predictedRobotPose, fieldToTarget);

        if(!isAtNeutralZone() && drive.atAimingGoal() && oscillationTiming == 0){
            double currentOscillation = (iterations*OSCILLATION_ANGLE) - OSCILLATION_ANGLE;
            rotationalValue = rotationalValue.plus(Rotation2d.fromDegrees(currentOscillation));
            
            iterations = (iterations + 1) % 3;
        }

        oscillationTiming = (oscillationTiming + 1) % 5;

        if(isAtNeutralZone()){
            // rotationalValue = LOB_DIRECTION;
            vision.setDesiredAprilTagGoal(AprilTagGoal.GLOBAL_LOCALIZATION);
        }else{
            vision.setDesiredAprilTagGoal(AprilTagGoal.SHOOTER_HUB_AIMING);
        }

        //Apply joystick driving along with aiming chassis
        drive.driveFieldCentricFacingAngle(speeds, rotationalValue);

        Logger.recordOutput("Predicted Pose", predictedRobotPose);
    }

    @Override
    public void end(boolean interrupted) {
        drive.isAiming = false;
    }

    @Override
    public boolean isFinished() {
        return MathUtil.applyDeadband(driver.getRightX(), deadband) > 0.0;
    }

    private Translation2d getFieldToTargetHub() {
        return RobotStatus.getInstance().getAllianceColor() == AllianceColor.RED ? 
            FieldConfig.getInstance().redHubCenter :
            FieldConfig.getInstance().blueHubCenter;
    }

    private Translation2d getFieldToNeutralZoneTarget() {
        return RobotStatus.getInstance().getAllianceColor() == AllianceColor.RED ? 
            (isAtLeftSide() ? FieldConfig.getInstance().redLeftLobTarget : FieldConfig.getInstance().redRightLobTarget) :
            (isAtLeftSide() ? FieldConfig.getInstance().blueLeftLobTarget : FieldConfig.getInstance().blueRightLobTarget);
    }

    private Rotation2d getAimingAngle(
        Pose2d robotPose,
        Translation2d fieldToTarget
    ) {
        double distanceX = fieldToTarget.getX() - robotPose.getX();
        double distanceY = fieldToTarget.getY() - robotPose.getY() - shooterOffset;

        double targetAngleRads = Math.atan2(distanceY, distanceX);

        Rotation2d targetRobotAngle = new Rotation2d(targetAngleRads).plus(offsetRotation);

        return targetRobotAngle;
    }

    private boolean isAtNeutralZone(){
        return RobotStatus.getInstance().getAllianceColor() == AllianceColor.RED ? 
            FieldConfig.getInstance().redHubCenter.getX() > drive.getPose().getX() :
            FieldConfig.getInstance().blueHubCenter.getX() < drive.getPose().getX();
    }

    private boolean isAtLeftSide(){
        return RobotStatus.getInstance().getAllianceColor() == AllianceColor.RED ? 
            FieldConfig.getInstance().redHubCenter.getY() > drive.getPose().getY() :
            FieldConfig.getInstance().blueHubCenter.getY() < drive.getPose().getY();
    }
}