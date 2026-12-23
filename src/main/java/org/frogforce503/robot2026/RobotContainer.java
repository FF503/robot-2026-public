package org.frogforce503.robot2026;


import org.frogforce503.robot2026.RobotStatus.Bot;
import org.frogforce503.robot2026.subsystems.indexer.Indexer;
import org.frogforce503.robot2026.subsystems.indexer.io.IndexerIO;
import org.frogforce503.robot2026.subsystems.indexer.io.IndexerIOSim;
import org.frogforce503.robot2026.subsystems.indexer.io.IndexerIOSpark;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;

import java.io.IOException;
import java.util.Set;
import java.util.function.Consumer;
import java.util.function.Supplier;

import org.frogforce503.lib.vision.apriltagdetection.VisionMeasurement;
import org.frogforce503.robot2026.RobotStatus.Bot;
import org.frogforce503.robot2026.auto.AutoChooser;
import org.frogforce503.robot2026.commands.aiming.AimAtHub;
import org.frogforce503.robot2026.commands.PathsOnTheFly;
import org.frogforce503.robot2026.commands.TeleOpCommands;
import org.frogforce503.robot2026.planners.ShotPlanner;
import org.frogforce503.robot2026.subsystems.climber.Climber;
import org.frogforce503.robot2026.subsystems.climber.climberhookio.ClimberHookIO;
import org.frogforce503.robot2026.subsystems.climber.climberhookio.ClimberHookIOSim;
import org.frogforce503.robot2026.subsystems.climber.climberhookio.ClimberHookIOSpark;
import org.frogforce503.robot2026.subsystems.drive.Drive;
import org.frogforce503.robot2026.subsystems.drive.DriveIOPhoenix;
import org.frogforce503.robot2026.subsystems.drive.DriveIOSim;
import org.frogforce503.robot2026.subsystems.feedback.DriverFeedback;
import org.frogforce503.robot2026.subsystems.feedback.DriverFeedbackIO;
import org.frogforce503.robot2026.subsystems.feedback.DriverFeedbackIOPhoenix;
import org.frogforce503.robot2026.subsystems.hood.Hood;
import org.frogforce503.robot2026.subsystems.hood.io.HoodIO;
import org.frogforce503.robot2026.subsystems.hood.io.HoodIOSim;
import org.frogforce503.robot2026.subsystems.hood.io.HoodIOSpark;
import org.frogforce503.robot2026.subsystems.indexer.Indexer;
import org.frogforce503.robot2026.subsystems.indexer.io.IndexerIO;
import org.frogforce503.robot2026.subsystems.indexer.io.IndexerIOSim;
import org.frogforce503.robot2026.subsystems.indexer.io.IndexerIOSpark;
import org.frogforce503.robot2026.subsystems.intake.Intake;
import org.frogforce503.robot2026.subsystems.intake.pivotIO.IntakePivotIO;
import org.frogforce503.robot2026.subsystems.intake.pivotIO.IntakePivotIOSim;
import org.frogforce503.robot2026.subsystems.intake.pivotIO.IntakePivotIOSpark;
import org.frogforce503.robot2026.subsystems.intake.rollerIO.IntakeRollerIO;
import org.frogforce503.robot2026.subsystems.intake.rollerIO.IntakeRollerIOSim;
import org.frogforce503.robot2026.subsystems.intake.rollerIO.IntakeRollerIOSpark;
import org.frogforce503.robot2026.subsystems.shooter.Shooter;
import org.frogforce503.robot2026.subsystems.shooter.io.ShooterIO;
import org.frogforce503.robot2026.subsystems.shooter.io.ShooterIOSim;
import org.frogforce503.robot2026.subsystems.shooter.io.ShooterIOSpark;
import org.frogforce503.robot2026.subsystems.turret.Turret;
import org.frogforce503.robot2026.subsystems.turret.io.TurretIO;
import org.frogforce503.robot2026.subsystems.turret.io.TurretIOSim;
import org.frogforce503.robot2026.subsystems.turret.io.TurretIOSpark;
import org.frogforce503.robot2026.subsystems.vision.Vision;
import org.frogforce503.robot2026.subsystems.vision.VisionConstants.AprilTagGoal;
import org.frogforce503.robot2026.subsystems.vision.VisionConstants.CameraName;
import org.frogforce503.robot2026.subsystems.vision.VisionSimulator;
import org.frogforce503.robot2026.subsystems.vision.io.apriltagdetection.AprilTagIO;
import org.frogforce503.robot2026.subsystems.vision.io.apriltagdetection.AprilTagIOPhotonSim;
import org.frogforce503.robot2026.subsystems.vision.io.apriltagdetection.AprilTagIOPhotonVision;
import org.frogforce503.robot2026.subsystems.vision.io.objectdetection.ObjectDetectionIO;
import org.frogforce503.robot2026.subsystems.vision.io.objectdetection.ObjectDetectionIOPhotonSim;
import org.frogforce503.robot2026.subsystems.vision.io.objectdetection.ObjectDetectionIOPhotonVision;
import org.json.simple.parser.ParseException;
import org.littletonrobotics.junction.LoggedRobot;

import com.pathplanner.lib.auto.NamedCommands;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import org.frogforce503.robot2026.commands.PathFinding;
import org.frogforce503.robot2026.commands.TeleOpCommands;
import org.frogforce503.robot2026.commands.TeleOpDrive;
import org.frogforce503.robot2026.commands.aiming.AimAtHub;
import org.frogforce503.robot2026.commands.aiming.AimChassis;
import org.frogforce503.robot2026.commands.aiming.AimTurret;
import org.frogforce503.robot2026.commands.characterization.Characterization;
import org.frogforce503.robot2026.commands.characterization.GainTuner;
import org.frogforce503.robot2026.commands.characterization.ShotMapTuner;
import org.frogforce503.robot2026.commands.PathsOnTheFly;
import org.frogforce503.robot2026.commands.characterization.WheelRadiusCharacterization;
import org.frogforce503.robot2026.subsystems.shooter.Shooter;
import org.frogforce503.robot2026.subsystems.shooter.ShooterConstants;
import org.frogforce503.robot2026.subsystems.shooter.io.ShooterIO;
import org.frogforce503.robot2026.subsystems.shooter.io.ShooterIOSim;
import org.frogforce503.robot2026.subsystems.shooter.io.ShooterIOSpark;
import org.frogforce503.robot2026.subsystems.hood.io.*;
import org.frogforce503.robot2026.subsystems.hood.Hood;
import org.frogforce503.robot2026.subsystems.hood.HoodConstants;
import org.frogforce503.robot2026.subsystems.intake.Intake;
import org.frogforce503.robot2026.subsystems.intake.pivotIO.IntakePivotIO;
import org.frogforce503.robot2026.subsystems.intake.pivotIO.IntakePivotIOSim;
import org.frogforce503.robot2026.subsystems.intake.pivotIO.IntakePivotIOSpark;
import org.frogforce503.robot2026.subsystems.intake.rollerIO.IntakeRollerIO;
import org.frogforce503.robot2026.subsystems.intake.rollerIO.IntakeRollerIOSim;
import org.frogforce503.robot2026.subsystems.intake.rollerIO.IntakeRollerIOSpark;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.trajectory.PathPlannerTrajectory;
import com.pathplanner.lib.util.FileVersionException;
import com.pathplanner.lib.util.FlippingUtil;

import org.frogforce503.robot2026.subsystems.turret.Turret;
import org.frogforce503.robot2026.subsystems.turret.io.TurretIO;
import org.frogforce503.robot2026.subsystems.turret.io.TurretIOSim;
import org.frogforce503.robot2026.subsystems.turret.io.TurretIOSpark;


import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.geometry.Translation2d;

import org.frogforce503.robot2026.subsystems.climber.Climber;
import org.frogforce503.robot2026.subsystems.climber.climberhookio.ClimberHookIO;
import org.frogforce503.robot2026.subsystems.climber.climberhookio.ClimberHookIOSim;
import org.frogforce503.robot2026.subsystems.climber.climberhookio.ClimberHookIOSpark;

/** Container to store all button bindings, subsystems, etc */
public class RobotContainer {
    // Subsystems
    public final Turret turret;
    public final Vision vision;
    

    // Suppliers
    public final Supplier<ChassisSpeeds> robotSpeedsSupplier;

    public final VisionSimulator visionSimulator = new VisionSimulator();
    public final Consumer<VisionMeasurement> visionConsumer;
    public final Supplier<Pose2d> robotPoseSupplier;
    public final Supplier<Double> turretAngleSupplier;
    public final Supplier<Double> hoodAngleSupplier;

    public final Supplier<Double> timeOfFlightSupplier;

    public final CommandXboxController driver = new CommandXboxController(0);
    public final CommandXboxController operator = new CommandXboxController(1);
    private double deadband = Robot.bot.getDriveHardware().joystickDeadband();

    public final TeleOpCommands teleOpCommands;

    public final Drive drive;
    public final Indexer indexer;
    public final PathsOnTheFly pathsOnTheFly;
    public final PathFinding pathFinding;
    public final AutoChooser autoChooser;
    private final ShotPlanner shotPlanner;
    
    public final Shooter shooter;
    public final Intake intake;
    public final DriverFeedback driverFeedback;
    public final Climber climber;

    public final Characterization characterization;

    public final Hood hood;

    
    private final Debouncer fastLaneCurrentFilter = new Debouncer(0.2);

    public RobotContainer() {
        Bot robot = RobotStatus.getInstance().getCurrentRobot();

        switch (robot){
            case SimBot:
                drive = new Drive(new DriveIOSim());
                robotPoseSupplier = () -> drive.getPose();
                robotSpeedsSupplier = () -> drive.inputs.Speeds;
                visionConsumer = visionMeasurement -> {drive.addVisionMeasurement(visionMeasurement);};

                turret = new Turret(
                    new TurretIOSim()
                );
                turretAngleSupplier = () -> turret.getAngle();
                
                intake = new Intake(
                    new IntakePivotIOSim(),
                    new IntakeRollerIOSim()
                );

                indexer = new Indexer(
                    new IndexerIOSim(false, true),
                    new IndexerIOSim(false, false)
                );

                shooter = new Shooter(new ShooterIOSim());
                climber = new Climber(new ClimberHookIOSim());
                hood = new Hood(
                    new HoodIOSim()
                );
                hoodAngleSupplier = ()-> hood.getHoodAngle();

                driverFeedback = new DriverFeedback(
                    new DriverFeedbackIO() {},driver, turretAngleSupplier, hoodAngleSupplier, robotPoseSupplier
                );

                vision = new Vision(
                    visionConsumer,
                    robotPoseSupplier,
                    new AprilTagIO[] {
                        new AprilTagIOPhotonSim(
                            CameraName.LEFT_CAMERA,
                            visionSimulator
                        ),
                        new AprilTagIOPhotonSim(
                            CameraName.RIGHT_CAMERA,
                            visionSimulator
                        ),
                        new AprilTagIOPhotonSim(
                            CameraName.BACK_CAMERA,
                            visionSimulator
                        ),
                    },
                    new ObjectDetectionIO[] {
                        new ObjectDetectionIOPhotonSim(
                            CameraName.FUEL_CAMERA,
                            visionSimulator
                        )
                    }
                );
                break;

            case PracticeBot:
                drive = new Drive(new DriveIOPhoenix());
                robotPoseSupplier = () -> drive.getPose();
                robotSpeedsSupplier = () -> drive.inputs.Speeds;
                visionConsumer = visionMeasurement -> {
                    drive.addVisionMeasurement(visionMeasurement);
                };

                turret = new Turret(
                    new TurretIO() {}
                );
                turretAngleSupplier = () -> drive.getPose().getRotation().getRadians();
                
                intake = new Intake(
                    new IntakePivotIOSpark(false),
                    new IntakeRollerIOSpark(true)
                );

                indexer = new Indexer(
                    new IndexerIOSpark(false, true), 
                    new IndexerIOSpark(true, false)
                );

                hood = new Hood(
                    new HoodIOSpark(true)
                );
                hoodAngleSupplier = ()-> hood.getHoodAngle();


                shooter = new Shooter(new ShooterIOSpark(false));
                climber = new Climber(new ClimberHookIOSpark(true));

                driverFeedback = new DriverFeedback(
                    new DriverFeedbackIO() {}, driver, turretAngleSupplier, hoodAngleSupplier, robotPoseSupplier
                );

                vision = new Vision(
                    visionConsumer,
                    robotPoseSupplier,
                    new AprilTagIO[] {
                        new AprilTagIOPhotonVision(
                            CameraName.LEFT_CAMERA
                        ),
                        new AprilTagIOPhotonVision(
                            CameraName.RIGHT_CAMERA
                        ),
                        new AprilTagIOPhotonVision(
                            CameraName.BACK_CAMERA
                        ),
                        new AprilTagIOPhotonVision(
                            CameraName.BACK_LEFT_CAMERA
                        )
                    },
                    new ObjectDetectionIO[] {}
                );

                break;
                

            case ProgrammingBot:
                drive = new Drive(new DriveIOPhoenix());
                robotPoseSupplier = () -> drive.getPose();
                robotSpeedsSupplier = () -> drive.inputs.Speeds;
                visionConsumer = visionMeasurement -> {drive.addVisionMeasurement(visionMeasurement);};

                turret = new Turret(
                    // new TurretIOSpark()
                    new TurretIO() {}
                );
                turretAngleSupplier = () -> turret.getAngle();
                
                intake = new Intake(
                    new IntakePivotIO() {},
                    new IntakeRollerIO() {}
                );
                
                indexer = new Indexer(
                    new IndexerIO() {},
                    new IndexerIO() {}
                );

                shooter = new Shooter(new ShooterIO() {});
                climber = new Climber(new ClimberHookIOSpark(true));
                hood = new Hood(
                    new HoodIOSpark(true)
                );
                hoodAngleSupplier = ()-> hood.getHoodAngle();

                driverFeedback = new DriverFeedback(
                    new DriverFeedbackIOPhoenix(), driver, turretAngleSupplier, hoodAngleSupplier, robotPoseSupplier
                );

                vision = new Vision(
                    visionConsumer,
                    robotPoseSupplier,
                    new AprilTagIO[] {
                        new AprilTagIOPhotonVision(
                            CameraName.LEFT_CAMERA
                        ),
                        new AprilTagIOPhotonVision(
                            CameraName.RIGHT_CAMERA
                        ),
                    },
                    new ObjectDetectionIO[] {
                        // new ObjectDetectionIOPhotonVision(
                        //     CameraName.FUEL_CAMERA
                        // )
                    }
                );
            
                break;

            case CompBot:
                drive = new Drive(new DriveIOPhoenix());
                
                robotPoseSupplier = () -> drive.getPose();
                robotSpeedsSupplier = () -> drive.inputs.Speeds;
                visionConsumer = visionMeasurement -> {drive.addVisionMeasurement(visionMeasurement);};

                turret = new Turret(
                    new TurretIO() {}
                );
                turretAngleSupplier = () -> turret.getAngle();
                
                // intake = new Intake(
                //     new IntakePivotIOSpark(false),
                //     new IntakeRollerIOSpark(false)
                // );
                 
                intake = new Intake(
                    new IntakePivotIO() {},
                    new IntakeRollerIO() {}
                );

                // indexer = new Indexer(
                //     new IndexerIOSpark(false, true), 
                //     new IndexerIOSpark(false,false) {}
                // );

                 indexer = new Indexer(
                    new IndexerIO() {}, 
                    new IndexerIO() {}
                );

                shooter = new Shooter(new ShooterIOSpark(false));
                climber = new Climber(new ClimberHookIO() {});
                hood = new Hood(
                    new HoodIO() {}
                );
                hoodAngleSupplier = ()-> hood.getHoodAngle();

                driverFeedback = new DriverFeedback(
                    new DriverFeedbackIO() {}, driver, turretAngleSupplier, hoodAngleSupplier, robotPoseSupplier
                );

                vision = new Vision(
                    visionConsumer,
                    robotPoseSupplier,
                    new AprilTagIO[] {
                        new AprilTagIOPhotonVision(
                            CameraName.LEFT_CAMERA
                        ),
                        new AprilTagIOPhotonVision(
                            CameraName.RIGHT_CAMERA
                        ),
                        new AprilTagIOPhotonVision(
                            CameraName.BACK_CAMERA
                        ),
                    },
                    new ObjectDetectionIO[] {
                        new ObjectDetectionIOPhotonVision(
                            CameraName.FUEL_CAMERA
                        )
                    }
                );
                break;
            default:
                drive = new Drive(new DriveIOPhoenix());
                robotPoseSupplier = () -> drive.getPose();
                robotSpeedsSupplier = () -> drive.inputs.Speeds;
                visionConsumer = visionMeasurement -> {drive.addVisionMeasurement(visionMeasurement);};

                turret = new Turret(
                    new TurretIO() {}
                );
                turretAngleSupplier = () -> turret.getAngle();
                
                intake = new Intake(
                    new IntakePivotIO() {},
                    new IntakeRollerIO() {}
                );
                
                indexer = new Indexer(
                    new IndexerIO() {},
                    new IndexerIO() {}
                );
                
                climber = new Climber(new ClimberHookIOSpark(true));
                shooter = new Shooter(new ShooterIO() {});
                hood = new Hood(
                    new HoodIO() {}
                );
                hoodAngleSupplier = ()-> hood.getHoodAngle();

                driverFeedback = new DriverFeedback(
                    new DriverFeedbackIO() {},driver, turretAngleSupplier, hoodAngleSupplier, robotPoseSupplier
                );

                vision = new Vision(
                    visionConsumer,
                    robotPoseSupplier,
                    new AprilTagIO[] {},
                    new ObjectDetectionIO[] {}
                );
        }

        this.timeOfFlightSupplier = () -> LoggedRobot.defaultPeriodSecs;

        this.pathsOnTheFly = new PathsOnTheFly(drive, vision);

        this.pathFinding = new PathFinding(drive);

        this.shotPlanner = new ShotPlanner(robotPoseSupplier);

        this.characterization = new Characterization(drive, (Voltage volts)->drive.runSysidDrive(volts));

        teleOpCommands = new TeleOpCommands(intake, indexer, hood, shooter, climber, shotPlanner);

        autoChooser = new AutoChooser(drive, pathsOnTheFly, pathFinding);
        
        initAutonCommands();

        configureButtonBindings();
    }
    private void configureButtonBindings() {
        
        // -------------- DRIVER BUTTONS -------------- 

        driver.a().whileTrue(
            new WheelRadiusCharacterization(drive)
        );
        
        driver.y().whileTrue(
            characterization.runQuasistatic()
        );

        driver.b().whileTrue(
            characterization.runDynamic()
        );

        driver.leftTrigger().onTrue(
            teleOpCommands.driverLeftTriggerOnTrue()
        ).onFalse(
            teleOpCommands.driverLeftTriggerOnFalse()
        );

        driver.rightTrigger().whileTrue(
            teleOpCommands.driverRightTriggerWhileTrue()
        ).onFalse(
           teleOpCommands.driverRightTriggerOnFalse()
        );

        driver.rightTrigger().debounce(0.1).onFalse(
            teleOpCommands.driverRightTriggerOnFalse()
        );

        driver.leftBumper().whileTrue(
            teleOpCommands.driverLeftBumperShotTuning()
        ).onFalse(
            teleOpCommands.driverRightTriggerOnFalse()
        );

        driver.rightBumper().whileTrue(
            new AimChassis(
                drive, 
                vision,
                driver,
                teleOpCommands,
                Rotation2d.k180deg
            )
        ).onTrue(
            teleOpCommands.shoot()
            // teleOpCommands.rampUpShooter()
        );

        driver.povUp().onTrue(
            Commands.runOnce(()->drive.seedFieldCentric(),drive)
        );

        // driver.a().whileTrue(
        //     new WheelRadiusCharacterization(drive)
        // );
        
        // -------------- OPERATOR BUTTONS -------------- 

        operator.y().onTrue(
            Commands.runOnce(()->teleOpCommands.toggleOpposingLob())
        ).onFalse(
            Commands.runOnce(()->teleOpCommands.toggleDefault())
        );

        operator.x().whileTrue(
            teleOpCommands.pivotAgitateFuel()
        );

        operator.a().onTrue(
            Commands.runOnce(()->teleOpCommands.toggleNeutralLob())
        ).onFalse(
            Commands.runOnce(()->teleOpCommands.toggleDefault())
        );

        operator.b().onTrue(
            Commands.runOnce(()->teleOpCommands.togglePlanner())
        ).onFalse(
            Commands.runOnce(()->teleOpCommands.toggleDefault())
        );

        operator.povDown().onTrue(
          Commands.runOnce(()->teleOpCommands.toggleTrench())  
        ).onFalse(
            Commands.runOnce(()->teleOpCommands.toggleDefault())
        );

        operator.povLeft().onTrue(
          Commands.runOnce(()->teleOpCommands.toggleDepot())
        ).onFalse(
            Commands.runOnce(()->teleOpCommands.toggleDefault())
        );

        operator.povRight().onTrue(
          Commands.runOnce(()->teleOpCommands.toggleTower())
        ).onFalse(
            Commands.runOnce(()->teleOpCommands.toggleDefault())
        );

        operator.povUp().onTrue(
          Commands.runOnce(()->teleOpCommands.toggleCloseToHub())
        ).onFalse(
            Commands.runOnce(()->teleOpCommands.toggleDefault())
        );
        
        operator.rightBumper().onTrue(
            teleOpCommands.operatorRightBumperOnTrue()
        ).onFalse(
            teleOpCommands.operatorRightBumperOnFalse()
        );
        
        operator.leftBumper().onTrue(
            teleOpCommands.hoodOverride()
        );

        operator.rightTrigger().onTrue(
            teleOpCommands.operatorRightTriggerOnTrue()
        ).onFalse(
            teleOpCommands.operatorRightTriggerOnFalse()
        );

        operator.leftTrigger().onTrue(
            teleOpCommands.operatorLeftTriggerOnTrue()
        ).onFalse(
            teleOpCommands.operatorLeftTriggerOnFalse()
        );
    }


    private void initAutonCommands(){
        NamedCommands.registerCommand("Bail", Commands.runOnce(autoChooser::allowBail));

        NamedCommands.registerCommand("Intake Up", teleOpCommands.intakeUp());
        NamedCommands.registerCommand("Intake", teleOpCommands.intakeAutonDown());
        
        NamedCommands.registerCommand("Hood Down", teleOpCommands.driverRightTriggerOnFalse());

        NamedCommands.registerCommand(
            "Shoot",
            Commands.parallel(
                new AimChassis(
                drive, 
                vision,
                driver,
                teleOpCommands,
                Rotation2d.k180deg
                ),
                teleOpCommands.driverRightTriggerWhileTrue()
            )
        );

        NamedCommands.registerCommand(
            "Use Global Localization",
            Commands.runOnce(() -> vision.setDesiredAprilTagGoal(AprilTagGoal.GLOBAL_LOCALIZATION))
        );

        // NamedCommands.registerCommand(
        //     "Ramp Up Shooter",
        //     teleOpCommands.rampUpShooter()
        // );

        NamedCommands.registerCommand(
            "Ramp Up Shooter",
            Commands.sequence(
                Commands.runOnce(() -> shooter.setShooterVelocity(ShooterConstants.TRENCH_AUTON_SHOT_RPM)),
                Commands.runOnce(() -> hood.setAngle(HoodConstants.TRENCH_AUTON_SHOT_ANGLE))
            )
        );

        NamedCommands.registerCommand(
            "Trench Auton Shot", 
            Commands.sequence(
                new AimChassis(
                drive, 
                vision,
                driver,
                teleOpCommands,
                Rotation2d.k180deg
            ).until(drive::atAimingGoal).withTimeout(0.7),
                Commands.waitSeconds(0.5),
                // Commands.runOnce(teleOpCommands::toggleTrenchAutonShot),
                Commands.runOnce(() -> shooter.setShooterVelocity(ShooterConstants.TRENCH_AUTON_SHOT_RPM)),
                Commands.runOnce(() -> hood.setAngle(HoodConstants.TRENCH_AUTON_SHOT_ANGLE)),
                Commands.waitUntil(shooter::atGoal).withTimeout(0.5),
                // teleOpCommands.shoot(),
                teleOpCommands.indexerOn(),
                teleOpCommands.pivotPushFuelToShooter(),
                teleOpCommands.pivotAgitateFuel()
            )
        );

        NamedCommands.registerCommand(
            "Robot Off-Course Check",
            Commands.waitUntil(() -> !drive.withinAutonTolerance())
        );

        NamedCommands.registerCommand(
            "Recover To Next Path",
            Commands.defer(() -> {
                return Commands.repeatingSequence(
                    pathFinding.run(autoChooser.getNextStartingPathPoint()).until(() -> !drive.withinAutonTolerance())
                ).until(
                    () -> 
                        robotPoseSupplier.get().getTranslation().getDistance(autoChooser.getNextStartingPathPoint().getTranslation()) < Units.inchesToMeters(5)
                );
            }, Set.of(drive))
        );

        NamedCommands.registerCommand(
            "Recover To Bump",
            Commands.sequence(
                Commands.runOnce(() -> drive.brake()).onlyIf(() -> !drive.withinAutonTolerance()),
                // Commands.repeatingSequence(
                pathFinding.autoRecoverToBump(() -> autoChooser.getAutoName().get().contains("Outpost"), () -> AutoBuilder.shouldFlip())
                        // .until(() -> !drive.withinAutonTolerance())
                .until(
                    () -> {
                        String bumpPoseToShootPosePath = autoChooser.getAutoName().get().contains("Outpost") ? "Outpost Far 3" : "Depot Far 3";
                        Pose2d targetPose = robotPoseSupplier.get();

                        // Quick Fix from VS Code for unhandled exceptions
                        try {
                            targetPose = PathPlannerPath.fromPathFile(bumpPoseToShootPosePath).getStartingHolonomicPose().get();
                            if (AutoBuilder.shouldFlip()) {
                                targetPose = FlippingUtil.flipFieldPose(targetPose);
                            }
                        } catch (FileVersionException | IOException | ParseException e) {
                            e.printStackTrace();
                        }

                        return robotPoseSupplier.get().getTranslation().getDistance(targetPose.getTranslation()) < Units.inchesToMeters(5);
                    }
                )
            )
        );

        // NamedCommands.registerCommand("Climb", Commands.print("Climb"));
        NamedCommands.registerCommand("Wait For CANRange", teleOpCommands.waitForCANRange());

        NamedCommands.registerCommand("AutoChooser Wait", autoChooser.autoChooserWait());
    }

    public void simulationPeriodic() {
        visionSimulator.update(robotPoseSupplier.get());
    }
}