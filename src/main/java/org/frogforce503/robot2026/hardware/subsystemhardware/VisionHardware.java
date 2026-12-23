package org.frogforce503.robot2026.hardware.subsystemhardware;

import java.util.EnumMap;

import org.frogforce503.robot2026.subsystems.vision.VisionConstants.CameraName;

import edu.wpi.first.math.geometry.Transform3d;

/**
 * Record containing the hardware configuration for the vision subsystem.
 * 
 * @param robotToFixedCameraOffsets  Map of fixed camera names to their transforms
 */
public record VisionHardware(
    EnumMap<CameraName, Transform3d> robotToFixedCameraOffsets
) {}