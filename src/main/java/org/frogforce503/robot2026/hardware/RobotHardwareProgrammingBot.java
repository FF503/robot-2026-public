package org.frogforce503.robot2026.hardware;

import com.ctre.phoenix6.swerve.utility.PhoenixPIDController;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;

import edu.wpi.first.math.controller.PIDController;
import org.frogforce503.robot2026.hardware.subsystemhardware.ShooterHardware;
import org.frogforce503.lib.motorcontrol.PIDConfig;
import org.frogforce503.robot2026.hardware.subsystemhardware.IndexerHardware;
import org.frogforce503.robot2026.hardware.subsystemhardware.IntakeHardware;
import org.frogforce503.lib.motorcontrol.FFConfig;
import org.frogforce503.robot2026.hardware.subsystemhardware.ClimberHardware;
import org.frogforce503.robot2026.hardware.subsystemhardware.DriveHardware;
import org.frogforce503.robot2026.hardware.subsystemhardware.FeedbackHardware;
import org.frogforce503.robot2026.hardware.tunerconstants.TunerConstantsProgrammingBot;

import java.util.EnumMap;

import org.frogforce503.robot2026.hardware.subsystemhardware.VisionHardware;
import org.frogforce503.robot2026.hardware.subsystemhardware.HoodHardware;
import org.frogforce503.robot2026.subsystems.vision.VisionConstants.CameraName;

import org.frogforce503.robot2026.hardware.subsystemhardware.TurretHardware;

import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;

public class RobotHardwareProgrammingBot extends RobotHardware {
    public RobotHardwareProgrammingBot() {
        // ------------------------- DRIVE -------------------------
        this.driveHardware = new DriveHardware(
            TunerConstantsProgrammingBot.DrivetrainConstants,
            TunerConstantsProgrammingBot.FrontLeft,
            TunerConstantsProgrammingBot.FrontRight,
            TunerConstantsProgrammingBot.BackLeft,
            TunerConstantsProgrammingBot.BackRight,
            new PhoenixPIDController(0, 0, 0),
            TunerConstantsProgrammingBot.FrontLeft.SpeedAt12Volts,
            1.5*Math.PI,
            12,
            0,
            2*Math.PI,
            2.5,
            TunerConstantsProgrammingBot.FrontLeft.WheelRadius,
            Math.hypot(TunerConstantsProgrammingBot.FrontLeft.LocationX, TunerConstantsProgrammingBot.FrontLeft.LocationY),
            Units.inchesToMeters(25),
            TunerConstantsProgrammingBot.FrontLeft.SlipCurrent,
            0.2,
            6.746,
            32.35,
            7.582,
            2.2,
            new PIDController(0.3, 0, 0.9),
            new PPHolonomicDriveController(
                new PIDConstants(0.25,0,0.1),
                new PIDConstants(3.0,0,0)
            )
        );

        // ------------------------- VISION -------------------------
        EnumMap<CameraName, Transform3d> robotToFixedCameraOffsets = new EnumMap<>(CameraName.class);

        robotToFixedCameraOffsets.put(
            CameraName.LEFT_CAMERA,
            new Transform3d(
                new Translation3d(Units.inchesToMeters(1.288), Units.inchesToMeters(11.525), Units.inchesToMeters(19.956)),
                new Rotation3d(Units.degreesToRadians(0), Units.degreesToRadians(-15), Units.degreesToRadians(15))  
            )
        );

        robotToFixedCameraOffsets.put(
            CameraName.RIGHT_CAMERA,
            new Transform3d(
                new Translation3d(Units.inchesToMeters(1.288), Units.inchesToMeters(-11.525), Units.inchesToMeters(31.721)),
                new Rotation3d(Units.degreesToRadians(0), Units.degreesToRadians(30), Units.degreesToRadians(10))
            )
        );

        robotToFixedCameraOffsets.put(
            CameraName.BACK_CAMERA,
            new Transform3d(
                new Translation3d(0, 0, 0),
                new Rotation3d(0, 0, 0)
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
        
        // ------------------------- SHOOTER -------------------------
        turretHardware = new TurretHardware(
            2,

            false, 
            4.0, 
            new Transform3d(
                new Translation3d(Units.inchesToMeters(6.5), Units.inchesToMeters(-6.5), Units.inchesToMeters(15.25)),
                new Rotation3d(0, 0, 0)            
            ), 
            Units.degreesToRadians(0),
            
            false,
            0.148, 
            35, 
            
            Math.toRadians(-185), Math.toRadians(185),
            
            new TrapezoidProfile.Constraints(Math.toRadians(800), Math.toRadians(1500)),
            
            new PIDConfig(0.5, 0.0, 0.0),
            new PIDConfig(0.5, 0.0, 0.0),
            new PIDConfig(0.5, 0.0, 0.0),
            new PIDConfig(0.5, 0.0, 0.0),
            new FFConfig(0.0, 0.0, 0.2, 0.0)
        );

        // ------------------------- INDEXER -------------------------
        // Car Wash
        this.carWashHardware = new IndexerHardware(
            3,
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
            new PIDConfig(0.0, 0.0, 0.0, 0.0),
            new PIDConfig(0.0, 0.0, 0.0, 0.0),
            new PIDConfig(0.0, 0.0, 0.0, 0.0),
            new PIDConfig(0.0, 0.0, 0.0, 0.0),
            new FFConfig()
        );
        // Fast Lane
        this.fastLaneHardware = new IndexerHardware(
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
            3500, 
            new PIDConfig(0.1, 0.0, 0.0, 0.0),
            new PIDConfig(0.1, 0.0, 0.0, 0.0),
            new PIDConfig(0.1, 0.0, 0.0, 0.0),
            new PIDConfig(0.1, 0.0, 0.0, 0.0),
            new FFConfig()
        );

        // ------------------------- INTAKE -------------------------
        this.intakeHardware = new IntakeHardware(
            // Pivot
            5,
            true,
            true,
            15.0,
            0.724,
            80,
            100*(Math.PI/180),
            360*(Math.PI/180),
            57,
            57,
            new PIDConfig(0.06,0,0.0),
            new PIDConfig(0,0,0),
            new PIDConfig(0,0,0),
            new PIDConfig(0,0,0),
            new FFConfig(0.0, 0.0, 0.0, 0.0),
            
            //Roller
            6,
            7,
            false,
            true,
            1.0,
            60,
            -Math.PI*6,
            Math.PI*6,
            new PIDConfig(0.0003,0,0.0005),
            new PIDConfig(0,0,0),
            new PIDConfig(0,0,0),
            new PIDConfig(0,0,0),
            0.00015
        );
        this.feedbackHardware = new FeedbackHardware (
            21,
            8
        );

        // ------------------------- SHOOTER -------------------------
        shooterHardware = new ShooterHardware(
            // Motor CAN IDs
            8,      // leaderId - Change to your actual CAN ID
            new int[]{9},      // followerId - Change to your actual CAN ID
            
            // Motor inversions
            false,   // leaderInverted - test on robot and adjust
            new boolean[]{true},    // followerInverted - Usually opposite of leader for flywheels
            
            // Mechanism ratio (output rotations per motor rotation)
            1.0,     // mechanismRatio - 1:1 if direct drive, adjust if geared

            40,    // currentLimit - Amps per motor (NEO free current ~105A, set conservative)
            0.0,
            
            new PIDConfig(0,0,0),
            new PIDConfig(0,0,0),
            new PIDConfig(0,0,0),
            new PIDConfig(0,0,0),

            new FFConfig(0, 0, 0, 0)
        );
        // ------------------------- HOOD -------------------------
        this.hoodHardware = new HoodHardware(
            7,
            false,
            false,
            1.0/15.0, //mechanism ratio
            0.0, //zero offset
            20, //current limit
            10.0, //max velocity
            20.0, //max acceleration
            new PIDConfig(0.0, 0.0, 0.0), //slot 0
            new PIDConfig(0.0, 0.0, 0.0), //slot 1
            new PIDConfig(0.0, 0.0, 0.0), //slot 2
            new PIDConfig(0.0, 0.0, 0.0), //slot 3
            new FFConfig(0.0, 0.0, 0.0, 0.0), //feedforward config
            0.0, //min angle
            36, //max angle
            10
        );

        this.climberHardware = new ClimberHardware( 
            //---------------------ClimberHookHardware-----------------------//

            11, 1, // Hook Motor ID and Hook Limit Switch ID

            false, // Hook Inverted
            27.0, // Hook Mechanism Ratio - 3:1 or 6:1
            1.0, // Hook Pulley Radius in Inches
            1.0, // Inches
            80, // Hook Current Limit 
            5.0, 10.0, // Min and Max Position 
            10.0,2.0, // Max Velocity and Acceleration in rotations

            new PIDConfig(1.0, 0.0, 0.0), // Slot 0 PID Config
            new PIDConfig(1.0, 0.0, 0.0), // Slot 1 PID Config
            new PIDConfig(1.0, 0.0, 0.0), // Slot 2 PID Config
            new PIDConfig(1.0, 0.0, 0.0), // Slot 3 PID Config
            new FFConfig(0.0,0.0,1.0,0.0) //FFConfig
        );
    }
}
    

