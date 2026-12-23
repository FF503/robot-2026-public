package org.frogforce503.robot2026.subsystems.feedback;

import java.lang.Cloneable;
import java.lang.Override;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.inputs.LoggableInputs;

public class DriverFeedbackIOInputsAutoLogged extends DriverFeedbackIO.DriverFeedbackIOInputs implements LoggableInputs, Cloneable {
  @Override
  public void toLog(LogTable table) {
    table.put("Data", data);
  }

  @Override
  public void fromLog(LogTable table) {
    data = table.get("Data", data);
  }

  public DriverFeedbackIOInputsAutoLogged clone() {
    DriverFeedbackIOInputsAutoLogged copy = new DriverFeedbackIOInputsAutoLogged();
    copy.data = this.data;
    return copy;
  }
}
