package org.frogforce503.robot2026.commands.characterization;

import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;

import java.util.function.Consumer;

import org.frogforce503.robot2026.subsystems.drive.Drive;

import com.ctre.phoenix6.SignalLogger;

import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

public class Characterization{
    private final SysIdRoutine routine;
   

    public Characterization(Drive drive,Consumer<Voltage> SysIDMode){
        this.routine = new SysIdRoutine(
            new SysIdRoutine.Config(
                null,        // Use default ramp rate (1 V/s)
                Volts.of(4), // Reduce dynamic step voltage to 4 to prevent brownout
                Time.ofBaseUnits(5, Seconds),        // Use default timeout (10 s)
                            // Log state with Phoenix SignalLogger class
                (state) -> SignalLogger.writeString("SysID State", state.toString())
            ),
            new SysIdRoutine.Mechanism(
                SysIDMode,
                null,
                drive
            )
        );
    }

    public Command runQuasistatic(){
        return Commands.sequence(
            routine.quasistatic(SysIdRoutine.Direction.kForward).withTimeout(4),
            routine.quasistatic(SysIdRoutine.Direction.kReverse).withTimeout(4)
        );
    }

    public Command runDynamic(){
        return Commands.sequence(
            routine.dynamic(SysIdRoutine.Direction.kForward).withTimeout(4),
            routine.dynamic(SysIdRoutine.Direction.kReverse).withTimeout(4)
        );
    }
}
