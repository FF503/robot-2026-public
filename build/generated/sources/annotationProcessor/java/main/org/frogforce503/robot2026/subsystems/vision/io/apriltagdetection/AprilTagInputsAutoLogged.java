package org.frogforce503.robot2026.subsystems.vision.io.apriltagdetection;

import java.lang.Cloneable;
import java.lang.Override;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.inputs.LoggableInputs;

public class AprilTagInputsAutoLogged extends AprilTagIO.AprilTagInputs implements LoggableInputs, Cloneable {
  @Override
  public void toLog(LogTable table) {
    table.put("PersistingOldResults", persistingOldResults);
    table.put("Connected", connected);
    table.put("HasTargets", hasTargets);
    table.put("TrackedAprilTags", trackedAprilTags);
  }

  @Override
  public void fromLog(LogTable table) {
    persistingOldResults = table.get("PersistingOldResults", persistingOldResults);
    connected = table.get("Connected", connected);
    hasTargets = table.get("HasTargets", hasTargets);
    trackedAprilTags = table.get("TrackedAprilTags", trackedAprilTags);
  }

  public AprilTagInputsAutoLogged clone() {
    AprilTagInputsAutoLogged copy = new AprilTagInputsAutoLogged();
    copy.persistingOldResults = this.persistingOldResults;
    copy.connected = this.connected;
    copy.hasTargets = this.hasTargets;
    copy.trackedAprilTags = this.trackedAprilTags.clone();
    return copy;
  }
}
