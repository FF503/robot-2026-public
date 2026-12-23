package org.frogforce503.robot2026.subsystems.hood.io;

import java.lang.Cloneable;
import java.lang.Override;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.inputs.LoggableInputs;

public class HoodIOInputsAutoLogged extends HoodIO.HoodIOInputs implements LoggableInputs, Cloneable {
  @Override
  public void toLog(LogTable table) {
    table.put("Data", data);
  }

  @Override
  public void fromLog(LogTable table) {
    data = table.get("Data", data);
  }

  public HoodIOInputsAutoLogged clone() {
    HoodIOInputsAutoLogged copy = new HoodIOInputsAutoLogged();
    copy.data = this.data;
    return copy;
  }
}
