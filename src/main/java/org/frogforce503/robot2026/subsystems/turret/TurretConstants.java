package org.frogforce503.robot2026.subsystems.turret;

import edu.wpi.first.math.util.Units;

public class TurretConstants {
    // Constraints
    public static double POSITION_TOLERANCE = Units.degreesToRadians(1.0);
    public static double ABS_ENCODER_WRAP_AROUND_RANGE = Units.degreesToRotations(5);

    // Goals (robot-relative angles in radians)
    public static double FACING_FORWARD = Units.degreesToRadians(0);
    public static double FACING_LEFT = Units.degreesToRadians(90);
    public static double FACING_RIGHT = Units.degreesToRadians(270);
    public static double FACING_BACKWARDS = Units.degreesToRadians(180);
}