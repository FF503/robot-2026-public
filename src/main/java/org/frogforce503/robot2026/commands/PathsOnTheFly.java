package org.frogforce503.robot2026.commands;

import java.io.IOException;
import java.util.List;
import java.util.Set;
import java.util.function.BooleanSupplier;

import org.frogforce503.robot2026.subsystems.drive.Drive;
import org.frogforce503.robot2026.subsystems.vision.Vision;
import org.frogforce503.robot2026.subsystems.vision.VisionConstants.AprilTagGoal;
import org.json.simple.parser.ParseException;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.IdealStartingState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.Waypoint;
import com.pathplanner.lib.trajectory.PathPlannerTrajectory;
import com.pathplanner.lib.util.FileVersionException;
import com.pathplanner.lib.util.FlippingUtil;

import org.frogforce503.robot2026.RobotStatus;
import org.frogforce503.robot2026.RobotStatus.AllianceColor;
import org.frogforce503.robot2026.fields.FieldConfig;

import org.frogforce503.robot2026.Robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;

public class PathsOnTheFly {

    private final Drive drive;
    private final Vision vision;
    private final PathConstraints constraints;

    private final Pose2d towerPose;

    private final double robotWidth;
    private final double climberOffsetX;

    public PathsOnTheFly(Drive drive, Vision vision){
        this.drive = drive;
        this.vision  = vision;
        this.constraints = new PathConstraints(
            Robot.bot.getDriveHardware().maxSpeed(), 
            Robot.bot.getDriveHardware().maxAutonAccel(), 
            Robot.bot.getDriveHardware().maxRotSpeed(), 
            Robot.bot.getDriveHardware().maxRotAccel()
        );

        this.towerPose = RobotStatus.getInstance().getAllianceColor() == AllianceColor.RED ? 
            new Pose2d(FieldConfig.getInstance().redTowerCenter, Rotation2d.kZero):
            new Pose2d(FieldConfig.getInstance().blueTowerCenter, Rotation2d.kZero);

        this.robotWidth = Robot.bot.getDriveHardware().driveWidth();
        this.climberOffsetX = Robot.bot.getClimberHardware().robotToClimberXOffset();
    }

    /**
     * This takes a robot-relative translation and drives, saves the drive rotation
     * @param targetTranslation
     * @return
     */
    public Command driveToPose(Translation2d targetTranslation){

        Pose2d drivePose = drive.getPose();

        //Use the current pose and target pose to create path
        List<Waypoint> waypoints = PathPlannerPath.waypointsFromPoses(
            drivePose,
            drivePose.plus(new Transform2d(targetTranslation, Rotation2d.kZero))
        );

        //Generate path with waypoints and constraints
        PathPlannerPath path = new PathPlannerPath(
            waypoints,
            constraints,
            null, // The ideal starting state, this is only relevant for pre-planned paths, so can be null for on-the-fly paths.
            new GoalEndState(0.0, drivePose.getRotation()) // Goal end state. You can set a holonomic rotation here. If using a differential drivetrain, the rotation will have no effect.
        );

        // Prevent the path from being flipped if the coordinates are already correct
        path.preventFlipping = true;

        return AutoBuilder.followPath(path);
    }

    public Command driveToPose(Pose2d targetPose){
        //Use the current pose and target pose to create path
        List<Waypoint> waypoints = PathPlannerPath.waypointsFromPoses(
            drive.getPose(),
            targetPose
        );

        //Generate path with waypoints and constraints
        PathPlannerPath path = new PathPlannerPath(
            waypoints,
            constraints,
            null, // The ideal starting state, this is only relevant for pre-planned paths, so can be null for on-the-fly paths.
            new GoalEndState(0.0, targetPose.getRotation()) // Goal end state. You can set a holonomic rotation here. If using a differential drivetrain, the rotation will have no effect.
        );

        // Prevent the path from being flipped if the coordinates are already correct
        path.preventFlipping = true;

        return Commands.sequence(
            Commands.runOnce(()->vision.setDesiredAprilTagGoal(AprilTagGoal.GLOBAL_LOCALIZATION)),
            AutoBuilder.followPath(path)
        );
    }

    public Command driveToTower(){
        return Commands.defer(()->{
            Pose2d finalTarget = isAtLeftSide() ? 
            //Left side of the field (regardless of the driverstation)
            towerPose.plus(new Transform2d(-Units.inchesToMeters(climberOffsetX), (FieldConfig.getInstance().towerWidthY/2) + robotWidth, Rotation2d.kZero)):
            //Right side of the field (regardless of the driverstation)
            towerPose.plus(new Transform2d(Units.inchesToMeters(climberOffsetX), -(FieldConfig.getInstance().towerWidthY/2) - robotWidth, Rotation2d.k180deg));

            return driveToPose(finalTarget);
        },Set.of(drive));
    }

    public Command alignToTower(){
        return driveToPose(new Translation2d(0, -robotWidth/2));
    }

    private boolean isAtLeftSide(){
        return FieldConfig.getInstance().blueHubCenter.getY() < drive.getPose().getY();
    }

    public Command autoRecoverToBump(BooleanSupplier outpostSide, BooleanSupplier shouldFlip){
        return Commands.defer(() -> {
            String bumpPoseToShootPosePath = outpostSide.getAsBoolean() ? "Outpost Far 3" : "Depot Far 3";
            Pose2d targetPose = drive.getPose();

            // Quick Fix from VS Code for unhandled exceptions
            try {
                targetPose = PathPlannerPath.fromPathFile(bumpPoseToShootPosePath).getStartingHolonomicPose().get();
                if (shouldFlip.getAsBoolean()) {
                    targetPose = FlippingUtil.flipFieldPose(targetPose);
                }

            } catch (FileVersionException | IOException | ParseException e) {
                e.printStackTrace();
            }

            return driveToPose(targetPose);
        }, Set.of(drive));
    }
}
