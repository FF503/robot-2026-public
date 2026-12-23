package org.frogforce503.robot2026.commands.characterization;

import java.util.function.BiConsumer;
import java.util.function.Consumer;

import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class GainTuner extends Command{

    private BiConsumer<ProfiledPIDController,ArmFeedforward> pidConsumer;
    private Consumer<Double> setpointConsumer;

    private LoggedNetworkNumber kP;
    private LoggedNetworkNumber kI;
    private LoggedNetworkNumber kD;

    private LoggedNetworkNumber kS;
    private LoggedNetworkNumber kG;
    private LoggedNetworkNumber kV;
    private LoggedNetworkNumber kA;
    
    private LoggedNetworkNumber maxVel;
    private LoggedNetworkNumber maxAcc;

    private LoggedNetworkBoolean apply;
    private LoggedNetworkBoolean run;
    private LoggedNetworkNumber setpoint;

    public GainTuner(String key, BiConsumer<ProfiledPIDController,ArmFeedforward> pidConsumer,Consumer<Double> setpointConsumer, SubsystemBase subsystem){
        this.pidConsumer = pidConsumer;
        this.setpointConsumer = setpointConsumer;

        this.kP = new LoggedNetworkNumber("Tuning/" + key + "/kP",0);
        this.kI = new LoggedNetworkNumber("Tuning/" + key + "/kI",0);
        this.kD = new LoggedNetworkNumber("Tuning/" + key + "/kD",0);

        this.kS = new LoggedNetworkNumber("Tuning/" + key + "/kS",0);
        this.kG = new LoggedNetworkNumber("Tuning/" + key + "/kG",0);
        this.kV = new LoggedNetworkNumber("Tuning/" + key + "/kV",0);
        this.kA = new LoggedNetworkNumber("Tuning/" + key + "/kA",0);

        this.maxVel = new LoggedNetworkNumber("Tuning/" + key + "/Max Velocity",0);
        this.maxAcc = new LoggedNetworkNumber("Tuning/" + key + "/Max Acc",0);

        this.apply = new LoggedNetworkBoolean("Tuning/" + key + "/Apply PID", false);
        this.run = new LoggedNetworkBoolean("Tuning/" + key + "/Run Subsystem", false);
        this.setpoint = new LoggedNetworkNumber("Tuning/" + key + "/Setpoint",0);

        addRequirements(subsystem);
    }
    
    @Override
    public void initialize(){
        
    }

    @Override
    public void execute(){
        if(apply.get()){
            pidConsumer.accept(
                new ProfiledPIDController(
                    kP.get(), 
                    kI.get(), 
                    kD.get(), 
                    new TrapezoidProfile.Constraints(
                        maxVel.get(),
                        maxAcc.get()
                    )
                ),
                new ArmFeedforward(
                    kS.get(), 
                    kG.get(), 
                    kV.get(), 
                    kA.get()
                )
            );

            apply.set(false);
        }

        if(run.get()){
            setpointConsumer.accept(setpoint.get());
            run.set(false);
        }
    }

    @Override
    public boolean isFinished(){
        return false;
    }

    @Override
    public void end(boolean interrupted){
        
    }
}