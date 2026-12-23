package org.frogforce503.robot2026.subsystems.vision.io.objectdetection;

import java.lang.Cloneable;
import java.lang.Override;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.inputs.LoggableInputs;

public class ObjectDetectionInputsAutoLogged extends ObjectDetectionIO.ObjectDetectionInputs implements LoggableInputs, Cloneable {
  @Override
  public void toLog(LogTable table) {
    table.put("PersistingOldResults", persistingOldResults);
    table.put("Connected", connected);
    table.put("HasTargets", hasTargets);
    table.put("TrackedObjects", trackedObjects);
  }

  @Override
  public void fromLog(LogTable table) {
    persistingOldResults = table.get("PersistingOldResults", persistingOldResults);
    connected = table.get("Connected", connected);
    hasTargets = table.get("HasTargets", hasTargets);
    trackedObjects = table.get("TrackedObjects", trackedObjects);
  }

  public ObjectDetectionInputsAutoLogged clone() {
    ObjectDetectionInputsAutoLogged copy = new ObjectDetectionInputsAutoLogged();
    copy.persistingOldResults = this.persistingOldResults;
    copy.connected = this.connected;
    copy.hasTargets = this.hasTargets;
    copy.trackedObjects = this.trackedObjects.clone();
    return copy;
  }
}
