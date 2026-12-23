package org.frogforce503.robot2026.subsystems.climber.climberhookio;

import java.lang.Cloneable;
import java.lang.Override;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.inputs.LoggableInputs;

public class ClimberHookIOInputsAutoLogged extends ClimberHookIO.ClimberHookIOInputs implements LoggableInputs, Cloneable {
  @Override
  public void toLog(LogTable table) {
    table.put("Data", data);
  }

  @Override
  public void fromLog(LogTable table) {
    data = table.get("Data", data);
  }

  public ClimberHookIOInputsAutoLogged clone() {
    ClimberHookIOInputsAutoLogged copy = new ClimberHookIOInputsAutoLogged();
    copy.data = this.data;
    return copy;
  }
}
