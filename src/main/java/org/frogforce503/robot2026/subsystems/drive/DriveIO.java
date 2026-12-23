package org.frogforce503.robot2026.subsystems.drive;

import org.littletonrobotics.junction.AutoLog;
import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.units.measure.Voltage;

public interface DriveIO {
    
    @AutoLog
    public class DriveIOInputs extends SwerveDriveState{
        public Rotation2d gyroAngle = Rotation2d.kZero;
        public double[] modulePositions = new double[4];
        public double[] moduleVelocities = new double[4];

        public void fromState(SwerveDriveState state){
            //Necessary values for hardware
            this.Pose = state.Pose;
            this.ModuleStates = state.ModuleStates;
            this.Speeds = state.Speeds;
        }
    } 


     record CharacterizationState(
        double wheelPositionRad,
        double wheelVelocityRadPerSec) {}


    public void updateInputs(DriveIOInputs inputs);

    public void autonRobotRelativeSpeeds(ChassisSpeeds speeds);

    public void autonRobotRelativeSpeeds(ChassisSpeeds speeds, double[] wheelFeedforwardsX, double[] wheelFeedforwardsY);

    public void driveRobotRelative(ChassisSpeeds speeds);

    public void driveFieldCentric(ChassisSpeeds speeds);

    public void autonFieldSpeeds(ChassisSpeeds speeds);

    public void runSysidDrive(Voltage volts);

    public void runSysidRotation(Voltage volts);

    public void runSysidSteer(Voltage volts);

    public void brake();

    public void coast();

    public void resetGyro();

    public void resetPose(Pose2d pose);

    public void addVisionMeasurement(Pose2d estimate, double timestamp, Matrix<N3,N1> stdDevs);

    public void seedFieldCentric();

    public void driveFieldCentricFacingAngle(ChassisSpeeds speeds, Rotation2d targetDirection);
}
