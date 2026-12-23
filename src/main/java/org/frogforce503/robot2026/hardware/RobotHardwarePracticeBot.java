package org.frogforce503.robot2026.hardware;
        
import org.frogforce503.robot2026.hardware.tunerconstants.TunerConstantsPracticeBot;

import com.ctre.phoenix6.swerve.utility.PhoenixPIDController;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;

import edu.wpi.first.math.controller.PIDController;
import org.frogforce503.lib.motorcontrol.PIDConfig;
import org.frogforce503.robot2026.hardware.subsystemhardware.IndexerHardware;

import org.frogforce503.lib.motorcontrol.FFConfig;
import org.frogforce503.robot2026.hardware.subsystemhardware.ClimberHardware;
import org.frogforce503.robot2026.hardware.subsystemhardware.DriveHardware;
import org.frogforce503.robot2026.hardware.subsystemhardware.ShooterHardware;
import org.frogforce503.robot2026.hardware.subsystemhardware.FeedbackHardware;


import java.util.EnumMap;

import org.frogforce503.robot2026.hardware.subsystemhardware.VisionHardware;
import org.frogforce503.robot2026.hardware.subsystemhardware.HoodHardware;
import org.frogforce503.robot2026.hardware.subsystemhardware.IntakeHardware;
import org.frogforce503.robot2026.subsystems.vision.VisionConstants.CameraName;

import org.frogforce503.robot2026.hardware.subsystemhardware.TurretHardware;

import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;

public class RobotHardwarePracticeBot extends RobotHardware {
    public RobotHardwarePracticeBot() {
        // ------------- DRIVE ------------
        this.driveHardware = new DriveHardware(
            TunerConstantsPracticeBot.DrivetrainConstants,
            TunerConstantsPracticeBot.FrontLeft,
            TunerConstantsPracticeBot.FrontRight,
            TunerConstantsPracticeBot.BackLeft,
            TunerConstantsPracticeBot.BackRight,
            new PhoenixPIDController(11.0, 0, 0.2),
            TunerConstantsPracticeBot.FrontLeft.SpeedAt12Volts,
            2*Math.PI,
            12,
            10,
            10*Math.PI,
            2.5,
            TunerConstantsPracticeBot.FrontLeft.WheelRadius,
            Math.hypot(TunerConstantsPracticeBot.FrontLeft.LocationX, TunerConstantsPracticeBot.FrontLeft.LocationY),
            Units.inchesToMeters(30),
            TunerConstantsPracticeBot.FrontLeft.SlipCurrent,
            0.2,
            6.746,
            35.9,
            6.635,
            2.2,
            new PIDController(0.3, 0, 0.9),
            new PPHolonomicDriveController(
                new PIDConstants(5.0,0,0.1), //translational
                new PIDConstants(7.0,0,0) //rotational
            )
        );

        // ------------------------- VISION -------------------------
        EnumMap<CameraName, Transform3d> robotToFixedCameraOffsets = new EnumMap<>(CameraName.class);
        
        robotToFixedCameraOffsets.put(
            CameraName.LEFT_CAMERA,
            new Transform3d(
                new Translation3d(
                    Units.inchesToMeters(0.5), 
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
                    Units.inchesToMeters(-7.5000), 
                    Units.inchesToMeters(-14.727452), 
                    Units.inchesToMeters(19.954539)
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
                    Units.inchesToMeters(-12.082965), 
                    Units.inchesToMeters(-13.050000), 
                    Units.inchesToMeters(12.884997)
                ),
                new Rotation3d(
                    Units.degreesToRadians(0), 
                    Units.degreesToRadians(-15), 
                    Units.degreesToRadians(180)
                )
            )
        );

        robotToFixedCameraOffsets.put(
            CameraName.BACK_LEFT_CAMERA,
                new Transform3d(
                    new Translation3d(
                        Units.inchesToMeters(-12.054558), 
                        Units.inchesToMeters(14.075000), 
                        Units.inchesToMeters(20.738450)
                    ),
                    new Rotation3d(
                        Units.degreesToRadians(0),
                        Units.degreesToRadians(-30),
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

        turretHardware = new TurretHardware(
            6,

            true, 
            250.0, 
            new Transform3d(
                new Translation3d(
                    Units.inchesToMeters(-6.0), 
                    Units.inchesToMeters(-8.5), 
                    Units.inchesToMeters(13.91)
                ),
                new Rotation3d()            
            ), 
            Units.degreesToRadians(90),
            
            true,
            0.818, 
            60,
            
            Math.toRadians(-187), Math.toRadians(227),
            
            new TrapezoidProfile.Constraints(Math.toRadians(1200), Math.toRadians(2500)),
            
            new PIDConfig(2.0, 0.0, 0.0),
            new PIDConfig(0.0, 0.0, 0.0),
            new PIDConfig(0.0, 0.0, 0.0),
            new PIDConfig(0.0, 0.0, 0.0),
            new FFConfig(0.0, 0.0, 2.0, 0.0)
        );
      
        // ------------- CAR WASH -------------
        this.carWashHardware = new IndexerHardware(
            5, 
            36,
            6.75,
            10,
            17000,
            0.65,
            false,
            1.0, 
            0, 
            60, 
            Double.MAX_VALUE, 
            4200, 
            new PIDConfig(0.00001, 0.0, 0.000, 0.0),
            new PIDConfig(0.0, 0.0, 0.0, 0.0),
            new PIDConfig(0.0, 0.0, 0.0, 0.0),
            new PIDConfig(0.0, 0.0, 0.0, 0.0),
            new FFConfig(0, 0, 0.00221, 0)
        );

        // ------------- FAST LANE -------------
        this.fastLaneHardware = new IndexerHardware(
            7, 
            36,
            6.75,
            10,
            17000,
            0.65,
            false, 
            1.0, 
            0, 
            60, 
            Double.MAX_VALUE,
            3500, 
            new PIDConfig(0.00003, 0.0, 0.0, 0.0),
            new PIDConfig(0.0, 0.0, 0.0, 0.0),
            new PIDConfig(0.0, 0.0, 0.0, 0.0),
            new PIDConfig(0.0, 0.0, 0.0, 0.0),
            new FFConfig(0.0, 0.0, 0.00198, 0.0)
        );

        // ------------------------- INTAKE -------------------------
        this.intakeHardware = new IntakeHardware(
            // Pivot
            2,
            false,
            true,
            15.0,
            1-0.741,
            60,
            100*(Math.PI/180),
            360*(Math.PI/180),
            720,
            720,
            new PIDConfig(0.012,0,0.001),
            new PIDConfig(0,0,0),
            new PIDConfig(0,0,0),
            new PIDConfig(0,0,0),
            new FFConfig(0.0, 0.5, 0.45, 0.0),
            
            //Roller
            3,
            15,
            false,
            true,
            2.0,
            80,
            -2500,
            Double.MAX_VALUE,
            new PIDConfig(0.000005,0,0.000),
            new PIDConfig(0,0,0),
            new PIDConfig(0,0,0),
            new PIDConfig(0,0,0),
            0.00183
        );
        this.feedbackHardware = new FeedbackHardware(
            21,
            399
        );
        // ------------------------- SHOOTER -------------------------
        shooterHardware = new ShooterHardware(
            // Motor CAN IDs
            19,      // leaderId - Change to your actual CAN ID
            new int[]{
                11,
                12
            },      // followerId - Change to your actual CAN ID
            
            // Motor inversions
            false,   // leaderInverted - test on robot and adjust
            new boolean[]{
                true,
                false
            },    // followerInverted - Usually opposite of leader for flywheels
        
            // Mechanism ratio (output rotations per motor rotation)
            1.0,     // mechanismRatio - 1:1 if direct drive, adjust if geared
            
            80,    // currentLimit - Amps per motor (NEO free current ~105A, set conservative)
            Units.inchesToMeters(-0.875),
            
            new PIDConfig(0.000002,0,0.0000),
            new PIDConfig(0,0,0),
            new PIDConfig(0,0,0),
            new PIDConfig(0,0,0),

            new FFConfig(0, 0, 0.001897, 0)
        );
        
        // ------------- HOOD ------------
        this.hoodHardware = new HoodHardware(
            18,
            true,
            true,
            100.0, // mechanism ratio
            1-0.254, // zero offset
            60, // current limit
            10.0, // max velocity
            20.0, // max acceleration
            new PIDConfig(0.06, 0.0, 0.00), // slot 0
            new PIDConfig(0.0, 0.0, 0.0), // slot 1
            new PIDConfig(0.0, 0.0, 0.0), // slot 2
            new PIDConfig(0.0, 0.0, 0.0), // slot 3
            new FFConfig(0.0, 0.0, 0.0, 0.0), // feedforward config
            0, // min angle
            20,
            10 // max angle
        );

        this.climberHardware = new ClimberHardware(
            
            //---------------------ClimberHookHardware-----------------------//
            10, 
            0, // Hook Motor ID and Hook Limit Switch ID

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
    

