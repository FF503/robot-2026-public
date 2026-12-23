// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.frogforce503.robot2026;

import org.frogforce503.robot2026.hardware.RobotHardware;
import org.frogforce503.robot2026.hardware.RobotHardwareProgrammingBot;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.IterativeRobotBase;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Watchdog;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

import java.lang.reflect.Field;
import org.frogforce503.robot2026.commands.TeleOpDrive;

import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.filter.SlewRateLimiter;

import org.frogforce503.lib.motorcontrol.FFConfig;
import org.frogforce503.robot2026.commands.TeleOpDrive;
import org.frogforce503.robot2026.commands.aiming.AimTurret;
import org.frogforce503.robot2026.commands.characterization.GainTuner;
import org.frogforce503.robot2026.commands.characterization.ShotMapTuner;
import org.frogforce503.robot2026.hardware.RobotHardwareCompBot;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.frogforce503.robot2026.hardware.RobotHardwarePracticeBot;

import com.ctre.phoenix6.SignalLogger;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.util.StatusLogger;

/**
 * The VM is configured to automatically run this class, and to call the functions corresponding to
 * each mode, as described in the TimedRobot documentation. If you change the name of this class or
 * the package after creating this project, you must also update the build.gradle file in the
 * project.
 */
public class Robot extends LoggedRobot {
  private static final double loopOverrunWarningTimeout = 0.2;


  public static RobotHardware bot;
  private RobotContainer robotContainer;
  
  /*
   * Robot Constructor
   */
  public Robot() {
    RobotStatus.getInstance().setCurrentRobot(RobotStatus.Bot.PracticeBot);

    bot = switch (RobotStatus.getInstance().getCurrentRobot()) {
      case SimBot -> new RobotHardwarePracticeBot();
      case CompBot -> new RobotHardwareCompBot();
      case PracticeBot -> new RobotHardwarePracticeBot();
      case ProgrammingBot -> new RobotHardwareProgrammingBot();
      default -> new RobotHardwareCompBot();
    };
  }
 
  /**
   * This function is run when the robot is first started up and should be used for any
   * initialization code.
   */
  
  @Override
  public void robotInit() {
    StatusLogger.disableAutoLogging();
    SignalLogger.enableAutoLogging(false);
    // Commands.waitSeconds(20).andThen(Commands.runOnce(()->Threads.setCurrentThreadPriority(true, 10))); Fix #2 ALSO CHECK TELEOPINIT
    Logger.recordMetadata("ProjectName", "FF2026_" + RobotStatus.getInstance().getCurrentRobot().name().toUpperCase()); // Set a metadata value

    Logger.addDataReceiver(new NT4Publisher()); // Publish data to NetworkTables

    if (isReal()) { // RUNNING ON ROBORIO
      Logger.addDataReceiver(new WPILOGWriter("/media/sda1/logs"));
    } else { // REPLAY
        setUseTiming(false); // Run as fast as possible
        // String logPath = LogFileUtil.findReplayLog(); // Pull the replay log from AdvantageScope (or prompt the user)
        // Logger.setReplaySource(new WPILOGReader(logPath)); // Read replay log
        // Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim"))); // Save outputs to a new log
    
      }

    // FieldConfig.getInstance().setVenue(VENUE.SHOP);
    Logger.start();


    // Adjust loop overrun warning timeout
    try {
      Field watchdogField = IterativeRobotBase.class.getDeclaredField("m_watchdog");
      watchdogField.setAccessible(true);
      Watchdog watchdog = (Watchdog) watchdogField.get(this);
      watchdog.setTimeout(loopOverrunWarningTimeout);
    } catch (Exception e) {
      DriverStation.reportWarning("Failed to disable loop overrun warnings.", false);
    }
    
    //Comment out for SysID
    SignalLogger.stop();
    StatusLogger.stop();

    // Disable alerts for disconnected controllers
    DriverStation.silenceJoystickConnectionWarning(true);

    // Configure brownout voltage
    RobotController.setBrownoutVoltage(6.0);
    robotContainer = new RobotContainer();
    CommandScheduler.getInstance().schedule(robotContainer.autoChooser.warmUpCommand());
}

  @Override
  public void robotPeriodic() {
    CommandScheduler.getInstance().run();
  }

  @Override
  public void autonomousInit() {
    CommandScheduler.getInstance().schedule(robotContainer.autoChooser.useSelectedAuto());
  }

  @Override
  public void autonomousPeriodic() {}

  @Override
  public void teleopInit() {
    robotContainer.drive.setDefaultCommand(new TeleOpDrive(robotContainer.drive, robotContainer.driver));
    robotContainer.climber.setDefaultCommand(robotContainer.teleOpCommands.runClimberHookWithJoystick(robotContainer.operator));

    CommandScheduler.getInstance().schedule(
      new ShotMapTuner(robotContainer.drive, robotContainer.hood, robotContainer.shooter)
    );
  
    
    // CommandScheduler.getInstance().schedule(
    //   new GainTuner("Hood",
    //     (ProfiledPIDController pidHolder, ArmFeedforward feedforwardHolder)->{
    //         robotContainer.hood.setHoodPID(pidHolder.getP(),pidHolder.getI(),pidHolder.getD(),ClosedLoopSlot.kSlot0);
    //         robotContainer.hood.setHoodFeedForward(new FFConfig(feedforwardHolder.getKs(),0,0,0), ClosedLoopSlot.kSlot0);
    //     },
    //     (setpoint)->{
    //         robotContainer.hood.setAngle(setpoint);
    //     },
    //     robotContainer.hood
    //   )
    // );

    // CommandScheduler.getInstance().schedule(
    //   new GainTuner("Rolly Floor",
    //     (ProfiledPIDController pidHolder, ArmFeedforward feedforwardHolder)->{
    //         robotContainer.indexer.setCarWashPID(pidHolder.getP(),pidHolder.getI(),pidHolder.getD(),ClosedLoopSlot.kSlot0);
    //         robotContainer.indexer.setCarWashFeedforward(new FFConfig(feedforwardHolder), 0);
    //     },
    //     (setpoint)->{
    //         robotContainer.indexer.setCarWashVelocity(setpoint);
    //     },
    //     robotContainer.indexer
    //   )
    // );

    // CommandScheduler.getInstance().schedule(
    //   new GainTuner("Kicker",
    //     (ProfiledPIDController pidHolder, ArmFeedforward feedforwardHolder)->{
    //         robotContainer.indexer.setFastLanePID(pidHolder.getP(),pidHolder.getI(),pidHolder.getD(),ClosedLoopSlot.kSlot0);
    //         robotContainer.indexer.setFastLaneFeedForward(new FFConfig(feedforwardHolder), 0);
    //     },
    //     (setpoint)->{
    //         robotContainer.indexer.setFastLaneVelocity(setpoint);
    //     },
    //     robotContainer.indexer
    //   )
    // );

    // CommandScheduler.getInstance().schedule(
    //   new GainTuner("Shooter",
    //     (ProfiledPIDController pidHolder, ArmFeedforward feedforwardHolder)->{
    //         robotContainer.shooter.setShooterPID(pidHolder.getP(),pidHolder.getI(),pidHolder.getD(),ClosedLoopSlot.kSlot0);
    //         robotContainer.shooter.setShooterFeedForward(new FFConfig(feedforwardHolder).kV(), ClosedLoopSlot.kSlot0);
    //     },
    //     (setpoint)->{
    //         robotContainer.shooter.setShooterVelocity(setpoint);
    //     },
    //     robotContainer.shooter
    //   )
    // );
    
    // CommandScheduler.getInstance().schedule(
    //   new GainTuner("Pivot",
    //     (ProfiledPIDController pidHolder, ArmFeedforward feedforwardHolder)->{
    //         robotContainer.intake.setPivotPID(pidHolder.getP(),pidHolder.getI(),pidHolder.getD(),ClosedLoopSlot.kSlot0);
    //         robotContainer.intake.setPivotFeedforward(feedforwardHolder.getKg(), feedforwardHolder.getKv(), ClosedLoopSlot.kSlot0);
    //     },
    //     (setpoint)->{
    //         robotContainer.intake.setPivotPosition(setpoint);
    //     },
    //     robotContainer.intake
    //   )
    // );

    // CommandScheduler.getInstance().schedule(
    //   new GainTuner("Intake Roller",
    //     (ProfiledPIDController pidHolder, ArmFeedforward feedforwardHolder)->{
    //         robotContainer.intake.setRollerPID(pidHolder.getP(),pidHolder.getI(),pidHolder.getD(),ClosedLoopSlot.kSlot0);
    //         robotContainer.intake.setRollerFeedforward(feedforwardHolder.getKv(), ClosedLoopSlot.kSlot0);
    //         robotContainer.intake.setRollerRateLimits(Double.MAX_VALUE, -Double.MAX_VALUE);
    //     },
    //     (setpoint)->{
    //         robotContainer.intake.setRollerVelocity(setpoint);
    //     },
    //     robotContainer.intake
    //   )
    // );
  }
  

  

  @Override
  public void teleopPeriodic() {}

  @Override
  public void disabledInit() {}

  @Override
  public void disabledPeriodic(){
    robotContainer.autoChooser.periodic();
    robotContainer.turret.seedRelativeEncoderFromAbsolute();
  }

  @Override
  public void testInit() {}

  @Override
  public void testPeriodic() {}

  @Override
  public void simulationInit() {}

  @Override
  public void simulationPeriodic() {
    robotContainer.visionSimulator.update(robotContainer.robotPoseSupplier.get());
  }
}