package org.frogforce503.robot2026.subsystems.drive;

import java.util.List;

import org.frogforce503.lib.logging.LoggedTracer;
import org.frogforce503.lib.vision.apriltagdetection.VisionMeasurement;
import org.frogforce503.robot2026.Robot;
import org.frogforce503.robot2026.RobotStatus;
import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.util.DriveFeedforwards;
import com.pathplanner.lib.util.PathPlannerLogging;

public class Drive extends SubsystemBase{

    /*
     *  ---------------------- CURRENT WAYS TO FIX SWERVE CODE: ---------------------- 
     *  [#] The wheel radius is actually close to 2 (Colesons are 4" OD and 1.5" W)
     *  [#] Pro license them to use CANivore Timesync or Fused CANCoders
     *  [#] Heading stabilizer for driving
     *  [#] Properly tune drivebase
     */

    private DriveIO io;
    public DriveIOInputsAutoLogged inputs = new DriveIOInputsAutoLogged();
    private Field2d field;

    public boolean isAiming;
    private boolean atAimingGoal;
    private Rotation2d targetAimingAngle = Rotation2d.kZero;

    //This boolean says if you need to anchor from vision measurement
    private boolean anchor = false;

    Pose2d currentPose = new Pose2d();
    Pose2d goalAutonPose = new Pose2d();
    private List<Pose2d> autonPath;
    ChassisSpeeds currentVelocity = new ChassisSpeeds();

    public Drive(DriveIO io){
        this.io = io;

        RobotConfig config;
        try{
            config = RobotConfig.fromGUISettings();
        }catch(Exception e){
            config = new RobotConfig(Robot.bot.getDriveHardware().mass(), Robot.bot.getDriveHardware().MOI(), 
            new ModuleConfig(
                Robot.bot.getDriveHardware().wheelRadius(), 
                Robot.bot.getDriveHardware().maxSpeed(), 
                Robot.bot.getDriveHardware().wheelCOF(), 
                //Bunch of 0's here because these are throwaway values
                new DCMotor(0, 0, 0, 0, 0, 0).withReduction(Robot.bot.getDriveHardware().driveGearRatio()), 
                Robot.bot.getDriveHardware().slipCurrent(), 
                4
            ), 
            new Translation2d(Robot.bot.getDriveHardware().frontLeft().LocationX,Robot.bot.getDriveHardware().frontLeft().LocationY),
            new Translation2d(Robot.bot.getDriveHardware().frontRight().LocationX,Robot.bot.getDriveHardware().frontRight().LocationY),
            new Translation2d(Robot.bot.getDriveHardware().backLeft().LocationX,Robot.bot.getDriveHardware().backLeft().LocationY),
            new Translation2d(Robot.bot.getDriveHardware().backRight().LocationX,Robot.bot.getDriveHardware().backRight().LocationY)
            );
            e.printStackTrace();
        }

        AutoBuilder.configure(
            ()->{
                return this.currentPose;
            },
            (Pose2d pose)->{
                this.resetPose(pose);
            },
            ()->{
                return this.currentVelocity;
            },
            (ChassisSpeeds speeds, DriveFeedforwards feedforwards)->{
                this.autonRobotRelativeSpeeds(
                    speeds, 
                    feedforwards.robotRelativeForcesXNewtons(),
                    feedforwards.robotRelativeForcesYNewtons()
                );
            },
            Robot.bot.getDriveHardware().pathFollower(),
            config,
            ()->{
                if(DriverStation.getAlliance().isPresent()){
                    return DriverStation.getAlliance().get() == DriverStation.Alliance.Red;
                }
                return false;
            },
            this
        );

        PathPlannerLogging.setLogTargetPoseCallback((Pose2d targetPose)->{
            this.goalAutonPose = targetPose;
            Logger.recordOutput("Drive/Goal Auton Pose", goalAutonPose);
        });

        PathPlannerLogging.setLogActivePathCallback((List<Pose2d> poses)->{
            this.autonPath = poses;
        });

        this.field = new Field2d();
        SmartDashboard.putData("Field",field);
    }
    
    public Pose2d getPose(){
        return currentPose;
    }

    public List<Pose2d> getAutonPathAsPoses(){
        return autonPath;
    }

    @Override
    public void periodic(){
        LoggedTracer.reset();
        
        io.updateInputs(inputs);

        Logger.processInputs("Drive", inputs);

        this.updateInputs();

        if(this.isAiming){
            this.atAimingGoal = MathUtil.isNear(
                targetAimingAngle.getDegrees(),
                currentPose.getRotation().getDegrees(),
                DriveConstants.AIMING_TOLERANCE_DEGREES
            );
        }else{
            this.atAimingGoal = false;
        }

        outputTelemetry();

        field.setRobotPose(currentPose);
    }

     private void updateInputs() {
        currentPose = inputs.Pose;
        currentVelocity = inputs.Speeds;

    }

    public void outputTelemetry(){
        Logger.recordOutput("Drive/Inputs/Pose", currentPose);
        Logger.recordOutput("Drive/Inputs/Velocity", currentVelocity);
        Logger.recordOutput("Drive/Inputs/Velocity/Magnitude", Math.hypot(currentVelocity.vxMetersPerSecond, currentVelocity.vyMetersPerSecond));

        Logger.recordOutput("Drive/State/AttainedWheelSpeed", Units.metersToFeet(inputs.ModuleStates[0].speedMetersPerSecond));
        Logger.recordOutput("Drive/State/Current Speeds", currentVelocity.toString());

        SwerveModuleState[] states = inputs.ModuleStates;
        String[] moduleNames = {"frontLeft","frontRight","backLeft","backRight"};

        Logger.recordOutput("Drive/State/ModuleStates", states);

        for (int i = 0; i < states.length; i++) {
            SwerveModuleState state = states[i];

            Logger.recordOutput("Drive/Module/" + moduleNames[i] + "/Angle", state.angle.getDegrees());
            Logger.recordOutput("Drive/Module/" + moduleNames[i] + "/Velocity", state.speedMetersPerSecond);
        }

        Logger.recordOutput("Drive/Aiming/Is Aiming", isAiming);
        Logger.recordOutput("Drive/Aiming/Target Angle", targetAimingAngle);
        Logger.recordOutput("Drive/Aiming/At Goal", atAimingGoal);

        Logger.recordOutput("Drive/Auton/Target Pose",goalAutonPose);

        double distanceToTargetPose = Math.hypot(
            currentPose.getX()-goalAutonPose.getX(), 
            currentPose.getY()-goalAutonPose.getY()
        );

        Logger.recordOutput("Drive/In Auton Tolerance", MathUtil.isNear(0, distanceToTargetPose, DriveConstants.DRIVE_AUTON_TOLERANCE));
    }

    public boolean atAimingGoal(){
        return atAimingGoal;
    }
    
    public boolean withinAutonTolerance(){
        double distanceToTargetPose = Math.hypot(
            currentPose.getX()-goalAutonPose.getX(), 
            currentPose.getY()-goalAutonPose.getY()
        );

        return MathUtil.isNear(0, distanceToTargetPose, DriveConstants.DRIVE_AUTON_TOLERANCE);
    }

    public void brake(){
        io.brake();
    }

    public void coast(){
        io.coast();
    }

    public void resetGyro(){
        currentPose = new Pose2d(currentPose.getTranslation(), new Rotation2d());
        io.resetGyro();
    }

    /**
     * Optimized for Autonomous control 
    */
    public void autonFieldSpeeds(ChassisSpeeds speeds){
        io.autonFieldSpeeds(speeds);
    }

    public void needAnchor(){
        anchor = true;
    }

    /**
     * Optimized for Autonomous control 
    */
    public void autonRobotRelativeSpeeds(ChassisSpeeds speeds){
        io.autonRobotRelativeSpeeds(speeds);
    }

    /**
     * Optimized for Teleop control 
    */
    public void driveFieldCentric(ChassisSpeeds speeds){
        io.driveFieldCentric(speeds);
    }

    /**
     * Optimized for Teleop control 
    */
    public void driveFieldCentricFacingAngle(ChassisSpeeds speeds, Rotation2d targetDirection){
        this.targetAimingAngle = targetDirection;
        io.driveFieldCentricFacingAngle(speeds, targetDirection);
    }

    /**
     * Optimized for Teleop control 
    */
    public void driveRobotRelative(ChassisSpeeds speeds){
        io.driveRobotRelative(speeds);
    }

    /**
     * Optimized for Autonomous control, include wheel feedforwards
    */
    public void autonRobotRelativeSpeeds(ChassisSpeeds speeds, double[] wheelFeedforwardsX, double[] wheelFeedforwardsY){
        io.autonRobotRelativeSpeeds(speeds, wheelFeedforwardsX, wheelFeedforwardsY);
    }

    public Rotation2d getGyro(){
        return currentPose.getRotation();
    }

    public void resetPose(Pose2d pose){
        io.resetPose(pose);
    }

    public void runSysidDrive(Voltage volts){
        io.runSysidDrive(volts);
    }

    public void runSysidRotation(Voltage volts){
        io.runSysidRotation(volts);
    }

    public void runSysidSteer(Voltage volts){
        io.runSysidSteer(volts);
    }

    public void seedFieldCentric(){
        io.seedFieldCentric();
    }

    public Field2d getField(){
        return field;
    }

    public void addVisionMeasurement(VisionMeasurement measurement){
        if(anchor){
            io.resetPose(measurement.pose());
            anchor = false;
        }else{
            io.addVisionMeasurement(measurement.pose(), measurement.timestamp(), measurement.standardDeviations());
        }
    }
}
