package org.frogforce503.robot2026.subsystems.drive;

import org.frogforce503.robot2026.Robot;

import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.Timer;
import lombok.Setter;

public class DriveIOSim implements DriveIO {
    private final SwerveDriveKinematics kinematics;

    //Constant
    // private final double SIM_WHEEL_RADIUS_INCHES = 1.5;
    private final double CHASSIS_WIDTH = 10.5;
    
    // State, Variable that represents the current position of the swerve
    private SwerveModuleState[] states =
        new SwerveModuleState[] {
            new SwerveModuleState(),
            new SwerveModuleState(),
            new SwerveModuleState(),
            new SwerveModuleState()};


    @Setter private Pose2d currentPose = Pose2d.kZero; //Sets the default position to (0,0)
    private ChassisSpeeds currentVelocity = new ChassisSpeeds();

    SlewRateLimiter rotationLimiter = new SlewRateLimiter(Robot.bot.getDriveHardware().maxRotSpeed());

    private double lastUpdate = -1.0;
    private double dt = 0;


    // Characterization Data
    private double[] wheelPositionRad = new double[4];
    private double[] wheelVelocityRadPerSec = new double[4];

   public DriveIOSim() {
        //Total trackwidth of 21 inches
        this.kinematics = new SwerveDriveKinematics(
            new Translation2d(CHASSIS_WIDTH,CHASSIS_WIDTH),
            new Translation2d(CHASSIS_WIDTH,-CHASSIS_WIDTH),
            new Translation2d(-CHASSIS_WIDTH,CHASSIS_WIDTH),
            new Translation2d(-CHASSIS_WIDTH,-CHASSIS_WIDTH)
        );
    }

   // @Override
    public void setPose(Pose2d pose) {
        this.currentPose = pose;
    }

  //  @Override
    public void setAngle(Rotation2d angle) {
        this.currentPose = new Pose2d(this.currentPose.getTranslation(), angle);
    }

    @Override
    public void brake() {
        this.currentVelocity = new ChassisSpeeds();
    }
    public Rotation2d getGyroYaw() {
        return currentPose.getRotation();
    }

    private SwerveDriveState getCurrentState(Pose2d currentPose) {
        SwerveDriveState currentState = new SwerveDriveState();
        
        currentState.SuccessfulDaqs = 0;
        currentState.FailedDaqs = 0;
        currentState.Speeds = this.currentVelocity;
        currentState.Pose = currentPose;
        currentState.ModuleStates = this.states;
        currentState.OdometryPeriod = 0.02;

        return currentState;
    }

    @Override
    public void updateInputs(DriveIOInputs inputs) {
        SwerveDriveState currentState = getCurrentState(currentPose);

        inputs.fromState(currentState);

        for(int i =0;i<4;i++){
            inputs.modulePositions[i] = wheelPositionRad[i];
            inputs.moduleVelocities[i] = wheelVelocityRadPerSec[i];
        }

        inputs.gyroAngle = currentPose.getRotation();

        double t = Timer.getFPGATimestamp();

        if (lastUpdate > 0) {
            dt = t - lastUpdate;

            currentPose =
                currentPose.exp(
                    new Twist2d(
                        currentVelocity.vxMetersPerSecond * dt, 
                        currentVelocity.vyMetersPerSecond * dt, 
                        currentVelocity.omegaRadiansPerSecond * dt));
        }
        
        lastUpdate = t;
    }    

    @Override
    public void autonRobotRelativeSpeeds(ChassisSpeeds speeds) {
        this.currentVelocity = speeds;
        this.states = kinematics.toSwerveModuleStates(this.currentVelocity);
    }

    @Override
    public void autonRobotRelativeSpeeds(ChassisSpeeds speeds, double[] wheelFeedforwardsX, double[] wheelFeedforwardsY) {
        autonRobotRelativeSpeeds(speeds);
    }

    @Override
    public void driveRobotRelative(ChassisSpeeds speeds) {
        autonRobotRelativeSpeeds(speeds);
    }

    @Override
    public void driveFieldCentric(ChassisSpeeds speeds) {
        this.rotationLimiter.reset(currentPose.getRotation().getRadians());
        this.currentVelocity = ChassisSpeeds.fromFieldRelativeSpeeds(speeds, currentPose.getRotation());
    }

    @Override
    public void driveFieldCentricFacingAngle(ChassisSpeeds speeds, Rotation2d targetDirection) {
        Rotation2d calculatedRotation = new Rotation2d(rotationLimiter.calculate(targetDirection.getRadians()));
        this.currentPose = new Pose2d(currentPose.getX(), currentPose.getY(), calculatedRotation);
        this.currentVelocity = ChassisSpeeds.fromFieldRelativeSpeeds(speeds, calculatedRotation);
    }

    @Override
    public void autonFieldSpeeds(ChassisSpeeds speeds) {
        driveFieldCentric(speeds);
    }

    @Override
    public void coast() {}

    @Override
    public void resetGyro() {
        this.currentPose = new Pose2d(currentPose.getTranslation(), Rotation2d.kZero);
    }

    @Override
    public void resetPose(Pose2d pose) {
        this.currentPose = pose;
    }

    @Override
    public void addVisionMeasurement(Pose2d estimate, double timestamp, Matrix<N3, N1> stdDevs) {}


    public CharacterizationState getCharacterizationData(int moduleIndex) {
        return
            new CharacterizationState(
                wheelPositionRad[moduleIndex],
                wheelVelocityRadPerSec[moduleIndex]);
    }

    @Override
    public void seedFieldCentric(){
        currentPose = new Pose2d(currentPose.getX(),currentPose.getY(),Rotation2d.kZero);
    }

    @Override
    public void runSysidDrive(Voltage volts){}

    @Override
    public void runSysidRotation(Voltage volts){}

    @Override
    public void runSysidSteer(Voltage volts){}

}