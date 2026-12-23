package org.frogforce503.robot2026.subsystems.intake.rollerIO;

import java.lang.Cloneable;
import java.lang.Override;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.inputs.LoggableInputs;

public class IntakeRollerIOInputsAutoLogged extends IntakeRollerIO.IntakeRollerIOInputs implements LoggableInputs, Cloneable {
  @Override
  public void toLog(LogTable table) {
    table.put("LeaderData", leaderData);
    table.put("FollowerData", followerData);
  }

  @Override
  public void fromLog(LogTable table) {
    leaderData = table.get("LeaderData", leaderData);
    followerData = table.get("FollowerData", followerData);
  }

  public IntakeRollerIOInputsAutoLogged clone() {
    IntakeRollerIOInputsAutoLogged copy = new IntakeRollerIOInputsAutoLogged();
    copy.leaderData = this.leaderData;
    copy.followerData = this.followerData;
    return copy;
  }
}
