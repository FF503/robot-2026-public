package org.frogforce503.robot2026.subsystems.feedback;

import java.util.function.Supplier;

import org.frogforce503.robot2026.Robot;
import org.frogforce503.robot2026.RobotStatus;
import org.frogforce503.robot2026.RobotStatus.AllianceColor;
import org.frogforce503.robot2026.fields.FieldConfig;
import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.GenericHID.RumbleType;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;

public class DriverFeedback extends SubsystemBase{
    private final CommandXboxController driver;
    private final DriverFeedbackIO driverFeedBackIO;
    private final DriverFeedbackIOInputsAutoLogged inputs = new DriverFeedbackIOInputsAutoLogged();
    private final Supplier<Double> turretAngleSupplier;
    private final Supplier<Double> hoodAngleSupplier;
    private final Supplier<Pose2d> robotPoseSupplier;
    private double timeAboveTrench;


    DriverFeedbackConstants nextFeedbackPreset = DriverFeedbackConstants.restMode;

    public DriverFeedback(DriverFeedbackIO driverFeedbackIO, CommandXboxController driver, 
    Supplier<Double> turretAngleSupplier, Supplier<Double> hoodAngleSupplier, Supplier<Pose2d> robotPoseSupplier){
        this.driverFeedBackIO = driverFeedbackIO;
        this.driver = driver;
        this.turretAngleSupplier = turretAngleSupplier;
        this.hoodAngleSupplier = hoodAngleSupplier;
        this.robotPoseSupplier = robotPoseSupplier;
    }

    private boolean isAtNeutralZone(){
        return RobotStatus.getInstance().getAllianceColor() == AllianceColor.RED ? 
            FieldConfig.getInstance().redHubCenter.getX() > robotPoseSupplier.get().getX() :
            FieldConfig.getInstance().blueHubCenter.getX() < robotPoseSupplier.get().getX();
    }

    public void periodic() {

       if(hoodAngleSupplier.get() >= 4.5){
            nextFeedbackPreset = DriverFeedbackConstants.trenchMode;
        } else if (isAtNeutralZone()){
            nextFeedbackPreset = DriverFeedbackConstants.lobMode;
        } else if (isAtNeutralZone() == false){
            nextFeedbackPreset = DriverFeedbackConstants.shootMode;
        }

        driverFeedBackIO.updateInputs(inputs);
        Logger.processInputs("DriverFeedback/Inputs", inputs);

        // if(hoodAngleSupplier.get() <= 0.75){
        //     nextFeedbackPreset = DriverFeedbackConstants.trenchMode;
        // }

        driverFeedBackIO.setColor(nextFeedbackPreset);
    }

    public Command jammedFuel(double rumble, double time){
        return Commands.sequence(
            Commands.runOnce(()->{
                driver.setRumble(RumbleType.kBothRumble,rumble);
            }),
            Commands.waitSeconds(time),
            Commands.runOnce(
                ()->{
                    driver.setRumble(RumbleType.kBothRumble,0.0);
                }
            )
        );
    }

    public void restMode(){
        driverFeedBackIO.setColor(DriverFeedbackConstants.restMode);
    }
    public void nearReset(){
        driverFeedBackIO.setColor(DriverFeedbackConstants.turretReset);
    }
    public void setLobMode(){
        driverFeedBackIO.setColor(DriverFeedbackConstants.lobMode);
    }
    public void setShootMode(){
        driverFeedBackIO.setColor(DriverFeedbackConstants.shootMode);
    }
    public void trenchMode(){
        driverFeedBackIO.setColor(DriverFeedbackConstants.trenchMode);
    }

}
