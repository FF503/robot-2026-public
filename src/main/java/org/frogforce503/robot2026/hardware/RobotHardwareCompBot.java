package org.frogforce503.robot2026.hardware;

import org.frogforce503.robot2026.hardware.tunerconstants.TunerConstantsCompBot;

import com.ctre.phoenix6.swerve.utility.PhoenixPIDController;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;

import edu.wpi.first.math.controller.PIDController;
import org.frogforce503.lib.motorcontrol.PIDConfig;
import org.frogforce503.robot2026.hardware.subsystemhardware.IndexerHardware;
import org.frogforce503.robot2026.hardware.subsystemhardware.ClimberHardware;
import org.frogforce503.robot2026.hardware.subsystemhardware.DriveHardware;
import org.frogforce503.robot2026.hardware.subsystemhardware.FeedbackHardware;

import java.util.EnumMap;
import org.frogforce503.robot2026.hardware.subsystemhardware.ShooterHardware;

import org.frogforce503.lib.motorcontrol.FFConfig;
import org.frogforce503.robot2026.hardware.subsystemhardware.IntakeHardware;
import org.frogforce503.robot2026.hardware.subsystemhardware.VisionHardware;
import org.frogforce503.robot2026.hardware.subsystemhardware.HoodHardware;
import org.frogforce503.robot2026.subsystems.vision.VisionConstants.CameraName;
import org.frogforce503.robot2026.hardware.subsystemhardware.TurretHardware;

import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;

public class RobotHardwareCompBot extends RobotHardware {
    public RobotHardwareCompBot() {
        // ------------- DRIVE ------------
        this.driveHardware = new DriveHardware(
            TunerConstantsCompBot.DrivetrainConstants,
            TunerConstantsCompBot.FrontLeft,
            TunerConstantsCompBot.FrontRight,
            TunerConstantsCompBot.BackLeft,
            TunerConstantsCompBot.BackRight,
            new PhoenixPIDController(0, 0, 0),
            TunerConstantsCompBot.FrontLeft.SpeedAt12Volts,
            1.5*Math.PI,
            12,
            0,
            2 * Math.PI,
            2.5,
            TunerConstantsCompBot.FrontLeft.WheelRadius,
            Math.hypot(TunerConstantsCompBot.FrontLeft.LocationX, TunerConstantsCompBot.FrontLeft.LocationY),
            Units.inchesToMeters(30),
            TunerConstantsCompBot.FrontLeft.SlipCurrent,
            0.2,
            6.746,
            58.97,
            6.635,
            2.2,
            new PIDController(0.3, 0, 0.9),
            new PPHolonomicDriveController(
                new PIDConstants(0.25,0,0.1),
                new PIDConstants(3.0,0,0)
            )
        );
      
        // ------------- VISION -------------
        EnumMap<CameraName, Transform3d> robotToFixedCameraOffsets = new EnumMap<>(CameraName.class);

        robotToFixedCameraOffsets.put(
            CameraName.LEFT_CAMERA,
            new Transform3d(
                new Translation3d(
                    Units.inchesToMeters(0), 
                    Units.inchesToMeters(14.727452), 
                    Units.inchesToMeters(19.954539)
                ),
                new Rotation3d(
                    Units.degreesToRadians(0), 
                    Units.degreesToRadians(-15), 
                    Units.degreesToRadians(90)
                )
            )
        );


       
        robotToFixedCameraOffsets.put(
            CameraName.RIGHT_CAMERA,
            new Transform3d(
                new Translation3d(
                    Units.inchesToMeters(-4.325), 
                    Units.inchesToMeters(-14.596770), 
                    Units.inchesToMeters(11.922189)
                ),
                new Rotation3d(
                    Units.degreesToRadians(0), 
                    Units.degreesToRadians(-15), 
                    Units.degreesToRadians(270)
                )
            )
        );


        robotToFixedCameraOffsets.put(
            CameraName.BACK_CAMERA,
            new Transform3d(
                new Translation3d(
                    Units.inchesToMeters(-12.245515), 
                    Units.inchesToMeters(0), 
                    Units.inchesToMeters(18.459379)
                ),
                new Rotation3d(
                    Units.degreesToRadians(0), 
                    Units.degreesToRadians(-15), 
                    Units.degreesToRadians(180)
                )
            )
        );

       
        robotToFixedCameraOffsets.put(
            CameraName.FUEL_CAMERA,
            new Transform3d(
                new Translation3d(0, 0, 0),
                new Rotation3d(0, 0, 0)
            )
        );

     
        visionHardware = new VisionHardware(
            robotToFixedCameraOffsets
        );

        // ------------------------- TURRET -------------------------
        turretHardware = new TurretHardware(
            6, 

            true, 
            50.0, 
            new Transform3d(
                new Translation3d(
                    Units.inchesToMeters(-6),
                    Units.inchesToMeters(-8.5),
                    Units.inchesToMeters(13.910000)
                ),
                new Rotation3d()
            ), 
            Units.degreesToRadians(90),
            
            true,
            0.1789, 
            35, 
            
            //410 degree range
            Math.toRadians(-180), Math.toRadians(230),
            
            new TrapezoidProfile.Constraints(Math.toRadians(400), Math.toRadians(800)),
            
            new PIDConfig(1.8, 0.0, 0.0),
            new PIDConfig(0.2, 0.0, 0.0),
            new PIDConfig(0.3, 0.0, 0.0),
            new PIDConfig(0.4, 0.0, 0.0),
            new FFConfig(0.01, 0.0, 0.2, 0.0)
        );
      
      // ------------- CAR WASH -------------
    this.carWashHardware = new IndexerHardware(
            4, 
            0,
            6.75,
            6.75,
            9000,
            Units.inchesToMeters(16),
            false, 
            1.0, 
            0, 
            80, 
            Double.MAX_VALUE, 
            4200, 
            new PIDConfig(0.00003, 0.0, 0.0000, 0.0),
            new PIDConfig(0.0, 0.0, 0.0, 0.0),
            new PIDConfig(0.0, 0.0, 0.0, 0.0),
            new PIDConfig(0.0, 0.0, 0.0, 0.0),
            new FFConfig(0.0, 0, 0.00230, 0)
        );

        // ------------- FAST LANE -------------
        this.fastLaneHardware = new IndexerHardware(
            5,
            0,
            6.75,
            6.75,
            9000,
            Units.inchesToMeters(16),
            false, 
            1.0,
            0, 
            80, 
            Double.MAX_VALUE, 
            3500, 
            new PIDConfig(0.00006, 0.0, 0.0, 0.0),
            new PIDConfig(0.0, 0.0, 0.0, 0.0),
            new PIDConfig(0.1, 0.0, 0.0, 0.0),
            new PIDConfig(0.1, 0.0, 0.0, 0.0),
            new FFConfig(0.0, 0, 0.002037, 0)
        );

        // ------------------------- INTAKE -------------------------
        this.intakeHardware = new IntakeHardware(
            2,
            false,
            true,
            20,
            0.787,
            80,
            10*(Math.PI/180),
            180*(Math.PI/180),
            960,
            960,
            new PIDConfig(0.003,0,0.002),
            new PIDConfig(0,0,0),
            new PIDConfig(0,0,0),
            new PIDConfig(0,0,0),
            new FFConfig(0,0.0025,0,0),

            //Roller
            3,
            15,
            false,
            true,
            1,
            60,
            -Double.MAX_VALUE,
            Double.MAX_VALUE,
            new PIDConfig(0.000015,0,0),
            new PIDConfig(0,0,0),
            new PIDConfig(0,0,0),
            new PIDConfig(0,0,0),
            0.00183
            
        );
        this.feedbackHardware = new FeedbackHardware(
            11,
            250
        );

        // ------------------------- SHOOTER -------------------------
        shooterHardware = new ShooterHardware(
            // Motor CAN IDs
            9,      // leaderId - Change to your actual CAN ID
            new int[]{
                8
            },      // followerId - Change to your actual CAN ID
            
            // Motor inversions
            false,   // leaderInverted - test on robot and adjust
            new boolean[]{
                true
            },    // followerInverted - Usually opposite of leader for flywheels
            
            // Mechanism ratio (output rotations per motor rotation)
            1.0,     // mechanismRatio - 1:1 if direct drive, adjust if geared
            
            80,    // currentLimit - Amps per motor (NEO free current ~105A, set conservative)
            0.0,
            
            new PIDConfig(0.000055,0,0.0000),
            new PIDConfig(0,0,0),
            new PIDConfig(0,0,0),
            new PIDConfig(0,0,0),

            new FFConfig(0, 0, 0.00199, 0)
        );
        
        // ------------------------- HOOD -------------------------
        this.hoodHardware = new HoodHardware(
            7,
            false,
            false,
            1.0/15.0, //mechanism ratio
            0.8227, //zero offset
            20, //current limit
            10.0, //max velocity
            20.0, //max acceleration
            new PIDConfig(0.0165, 0.0, 0.022), //slot 0
            new PIDConfig(0.0, 0.0, 0.0), //slot 1
            new PIDConfig(0.0, 0.0, 0.0), //slot 2
            new PIDConfig(0.0, 0.0, 0.0), //slot 3
            new FFConfig(0.2, 0.0, 0.0, 0.0), //feedforward config
            //new Constraints(10.0, 20.0), //constraints
            0.5, //min angle
            34,
            10
        );

        //----------------------CLIMBER---------------------------------

        this.climberHardware = new ClimberHardware(
            
            //---------------------ClimberHookHardware-----------------------//
            10, 
            9, // Hook Motor ID and Hook Limit Switch ID

            true, // Hook Inverted
            45.0, // Hook Mechanism Ratio
            0.5, // Hook Pulley Radius in Inches
            2.0, // Inches
            80, // Hook Current Limit
            0.0, 13.5, // Min and Max Position in inches
            10.0,2.0, // Max Velocity and Max Acceleration in Rotations per second and Radians per second squared

            new PIDConfig(1.0, 0.0, 0.0), // Slot 0 PID Config
            new PIDConfig(1.0, 0.0, 0.0), // Slot 1 PID Config
            new PIDConfig(1.0, 0.0, 0.0), // Slot 2 PID Config
            new PIDConfig(1.0, 0.0, 0.0), // Slot 3 PID Config
            
            new FFConfig(0.0,0.0,1.0,0.0) //FFConfig    
        );
    }
}

    

