package org.frogforce503.robot2026.commands;

import java.io.IOException;
import java.util.Set;
import java.util.function.BooleanSupplier;

import org.frogforce503.robot2026.Robot;
import org.frogforce503.robot2026.subsystems.drive.Drive;
import org.json.simple.parser.ParseException;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.util.FileVersionException;
import com.pathplanner.lib.util.FlippingUtil;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;

public class PathFinding {
    private PathConstraints constraints;
    private final Drive drive;

    public PathFinding(Drive drive){
        this.constraints = new PathConstraints(
            Robot.bot.getDriveHardware().maxSpeed(), 
            Robot.bot.getDriveHardware().maxAutonAccel(), 
            Robot.bot.getDriveHardware().maxRotSpeed(), 
            Robot.bot.getDriveHardware().maxRotAccel()
        );

        this.drive = drive;
    }

    public Command run(Pose2d targetPose){
        return AutoBuilder.pathfindToPose(targetPose, constraints, 0.0);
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

            return this.run(targetPose);
        }, Set.of(drive));
    }
}
