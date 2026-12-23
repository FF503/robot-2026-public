package org.frogforce503.robot2026.subsystems.shooter.io;

import java.lang.Cloneable;
import java.lang.Override;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.inputs.LoggableInputs;

public class ShooterIOInputsAutoLogged extends ShooterIO.ShooterIOInputs implements LoggableInputs, Cloneable {
  @Override
  public void toLog(LogTable table) {
    table.put("MotorData", motorData);
  }

  @Override
  public void fromLog(LogTable table) {
    motorData = table.get("MotorData", motorData);
  }

  public ShooterIOInputsAutoLogged clone() {
    ShooterIOInputsAutoLogged copy = new ShooterIOInputsAutoLogged();
    copy.motorData = this.motorData.clone();
    return copy;
  }
}
