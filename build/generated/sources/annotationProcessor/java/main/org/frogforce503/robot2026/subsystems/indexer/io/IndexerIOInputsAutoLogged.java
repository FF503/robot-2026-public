package org.frogforce503.robot2026.subsystems.indexer.io;

import java.lang.Cloneable;
import java.lang.Override;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.inputs.LoggableInputs;

public class IndexerIOInputsAutoLogged extends IndexerIO.IndexerIOInputs implements LoggableInputs, Cloneable {
  @Override
  public void toLog(LogTable table) {
    table.put("Data", data);
  }

  @Override
  public void fromLog(LogTable table) {
    data = table.get("Data", data);
  }

  public IndexerIOInputsAutoLogged clone() {
    IndexerIOInputsAutoLogged copy = new IndexerIOInputsAutoLogged();
    copy.data = this.data;
    return copy;
  }
}
