package org.frogforce503.robot2026.subsystems.drive;

import org.frogforce503.lib.swerve.SwerveDriveCoast;
import org.frogforce503.robot2026.Robot;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.utility.PhoenixPIDController;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Voltage;

public class DriveIOPhoenix extends SwerveDrivetrain<TalonFX,TalonFX,CANcoder> implements DriveIO{
    
    private final StatusSignal<Angle> gyroSignal;

    @SuppressWarnings("unchecked")
    private final StatusSignal<Angle>[] drivePositionSignal = new StatusSignal[4];
    @SuppressWarnings("unchecked") 
    private final StatusSignal<AngularVelocity>[] driveVelocitySignal = new StatusSignal[4];

    private final PhoenixPIDController aimingGains;
    private final double maxAimingSpeed;

    public DriveIOPhoenix(){
        super(TalonFX::new, TalonFX::new, CANcoder::new, 
        Robot.bot.getDriveHardware().drivetrainConstants(),
        Robot.bot.getDriveHardware().frontLeft(),
        Robot.bot.getDriveHardware().frontRight(),
        Robot.bot.getDriveHardware().backLeft(),
        Robot.bot.getDriveHardware().backRight());

        gyroSignal = super.getPigeon2().getYaw();
        
        for(int i=0; i<4; i++){
            TalonFX driveMotor = super.getModule(i).getDriveMotor();
           
            drivePositionSignal[i] = driveMotor.getPosition();
            driveVelocitySignal[i] = driveMotor.getVelocity();

        }

        this.aimingGains = Robot.bot.getDriveHardware().aimingController();
        this.maxAimingSpeed = Robot.bot.getDriveHardware().maxRotSpeed();

        super.getOdometryThread().start();
    }

    @Override
    public void updateInputs(DriveIOInputs inputs){
        StatusSignal.refreshAll(gyroSignal);
        StatusSignal.refreshAll(drivePositionSignal);
        StatusSignal.refreshAll(driveVelocitySignal);

        inputs.fromState(super.getState());

        for(int i =0;i<4;i++){
            inputs.modulePositions[i] = drivePositionSignal[i].getValueAsDouble();
            inputs.moduleVelocities[i] = driveVelocitySignal[i].getValueAsDouble();
        }

        inputs.gyroAngle = new Rotation2d(gyroSignal.getValue());
    }

    @Override
    public void resetGyro(){
        super.getPigeon2().reset();
    }

    @Override
    /**
     * Optimized for Autonomous control 
    */
    public void autonRobotRelativeSpeeds(ChassisSpeeds speeds){
        super.setControl(
            new SwerveRequest.ApplyRobotSpeeds().withSpeeds(speeds)
        );
    }

    @Override
    /**
     * Optimized for Autonomous control 
    */
    public void autonFieldSpeeds(ChassisSpeeds speeds){
        super.setControl(
            new SwerveRequest.ApplyFieldSpeeds().withSpeeds(speeds)
        );
    }

    @Override
    /**
     * Optimized for Teleop control 
    */
    public void driveRobotRelative(ChassisSpeeds speeds){
        super.setControl(
            new SwerveRequest.RobotCentric()
                .withVelocityX(speeds.vxMetersPerSecond)
                .withVelocityY(speeds.vyMetersPerSecond)
                .withRotationalRate(speeds.omegaRadiansPerSecond)
        );
    }

    @Override
    /**
     * Optimized for Teleop control 
    */
    public void driveFieldCentric(ChassisSpeeds speeds){
        super.setControl(
            new SwerveRequest.FieldCentric()
                .withVelocityX(speeds.vxMetersPerSecond)
                .withVelocityY(speeds.vyMetersPerSecond)
                .withRotationalRate(speeds.omegaRadiansPerSecond)
        );
    }

    @Override
    /**
     * For tracking
     * @param speeds the target speeds to achieve (ROTATIONAL SPEEDS NOT USED) 
     * @param targetDirection the angle to keep
    */
    public void driveFieldCentricFacingAngle(ChassisSpeeds speeds, Rotation2d targetDirection){
        super.setControl(
            new SwerveRequest.FieldCentricFacingAngle()
                .withVelocityX(speeds.vxMetersPerSecond)
                .withVelocityY(speeds.vyMetersPerSecond)
                .withTargetDirection(targetDirection)
                .withHeadingPID(aimingGains.getP(), aimingGains.getI(), aimingGains.getD())
                .withMaxAbsRotationalRate(maxAimingSpeed)
        );
    }

    @Override
    public void brake(){
        super.setControl(new SwerveRequest.SwerveDriveBrake());
    }

    @Override
    public void coast(){
        super.setControl(new SwerveDriveCoast());
    }

    @Override
    public void addVisionMeasurement(Pose2d estimate, double timestamp, Matrix<N3, N1> stdDevs) {
        double newTimestamp = Utils.fpgaToCurrentTime(timestamp);

        if (stdDevs != null) {
            super.addVisionMeasurement(estimate, newTimestamp, stdDevs);
        } else {
            super.addVisionMeasurement(estimate, newTimestamp);
        }
    }

    @Override
    public void autonRobotRelativeSpeeds(ChassisSpeeds speeds, double[] wheelFeedforwardsX, double[] wheelFeedforwardsY){
        super.setControl(
            new SwerveRequest.ApplyRobotSpeeds()
            .withSpeeds(speeds)
            .withWheelForceFeedforwardsX(wheelFeedforwardsX)
            .withWheelForceFeedforwardsY(wheelFeedforwardsY)
        );
    }

    @Override
    public void resetPose(Pose2d pose){
        super.resetPose(pose);
    } 

    @Override
    public void runSysidDrive(Voltage volts){
        super.setControl(new SwerveRequest.SysIdSwerveTranslation().withVolts(volts));
    }

    @Override
    public void runSysidRotation(Voltage volts){
        super.setControl(new SwerveRequest.SysIdSwerveRotation().withRotationalRate(volts.magnitude()));
    }

    @Override
    public void runSysidSteer(Voltage volts){
        super.setControl(new SwerveRequest.SysIdSwerveSteerGains().withVolts(volts));
    }

    @Override
    public void seedFieldCentric(){
        super.seedFieldCentric();
    }
}
