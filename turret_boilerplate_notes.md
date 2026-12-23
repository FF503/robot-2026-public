# Turret Boilerplate Implementation Notes

## Overview
This document summarizes the boilerplate code additions to the turret subsystem for FRC robot 2026, enabling advanced control features including robot rotation compensation, vision-based tracking, and camera pose transformation.

## Features Implemented

### 1. Arbitrary Feedforward for Robot Rotational Speed
- **Purpose**: Compensate for robot angular velocity in turret control to maintain accuracy during robot rotation.
- **Implementation**:
  - Added `kOmega` tunable parameter for feedforward gain.
  - Modified feedforward calculation: `feedforward.calculate(...) + kOmega * robotAngularVelocity`
  - Added placeholder `getRobotAngularVelocity()` method (returns 0.0 until drivetrain integration).
- **Files Modified**: `Turret.java`
- **Tuning**: Accessible via AdvantageKit dashboard in tuning mode.

### 2. Closed-Loop Control for AprilTag Tracking
- **Purpose**: Enable turret to automatically point at detected AprilTags using vision data.
- **Implementation**:
  - Added `setTurretGoalFromAprilTag(Pose2d tagPose)` method.
  - Calculates turret angle using `Math.atan2()` from robot pose to tag pose.
  - Placeholder `getRobotPose()` method (returns origin until pose estimation integration).
- **Files Modified**: `Turret.java`
- **Dependencies**: Requires vision subsystem for tag pose data.

### 3. Closed-Loop Control for Field-Centric Pose Tracking
- **Purpose**: Allow turret to track arbitrary field positions using odometry/vision-fused robot pose.
- **Implementation**:
  - Added `setTurretGoalFromFieldPose(Pose2d targetPose)` method.
  - Similar calculation to AprilTag tracking but uses provided target pose.
- **Files Modified**: `Turret.java`
- **Use Cases**: Targeting specific field locations, game pieces, or scoring positions.

### 4. Camera Pose Relative to Robot
- **Purpose**: Provide vision system with camera's 3D pose relative to robot for accurate coordinate transformation.
- **Implementation**:
  - Added `CAMERA_TO_TURRET` transform constant in `TurretConstants.java`.
  - Added `getCameraPoseRelativeToRobot()` method returning `Pose3d`.
  - Calculates camera pose by combining turret rotation with camera offset.
- **Files Modified**: `TurretConstants.java`, `Turret.java`
- **Logging**: Comprehensive pose logging (X, Y, Z, Roll, Pitch, Yaw).

## Code Structure Changes

### TurretConstants.java
- Added 3D geometry imports (`Pose3d`, `Transform3d`, `Rotation3d`).
- Added placeholder target poses for testing.
- Added camera mounting offset constant.

### Turret.java
- Added geometry imports for 2D/3D poses.
- Added `kOmega` tunable for robot rotation compensation.
- Added tracking methods for vision and field pose control.
- Added camera pose method for vision integration.
- Enhanced logging for new features.
- Added placeholder methods for future subsystem integration.

### RobotContainer.java
- Added placeholder button binding comments for future command integration.

## Integration Points
- **Drivetrain Subsystem**: Needed for `getRobotAngularVelocity()` and robot pose.
- **Vision Subsystem**: Needed for AprilTag pose data and camera coordinate transformation.
- **Pose Estimation**: Needed for accurate robot field pose.
- **Commands**: Button bindings ready for command-based control.

## Testing and Validation
- Code compiles successfully with WPILib 2026.
- All methods are public and ready for command integration.
- Extensive logging via AdvantageKit for debugging.
- Placeholder implementations allow incremental development.

## Future Development
1. Implement actual drivetrain integration for robot velocity/pose.
2. Add vision subsystem with AprilTag detection.
3. Create commands for automated tracking behaviors.
4. Tune feedforward gains and camera offsets with real hardware.
5. Add safety limits and collision avoidance.

## Dependencies
- WPILib 2026
- AdvantageKit (logging and tuning)
- REVLib (motor control)
- Phoenix6 (motor control)

## Notes
- All new features use existing control framework (PID + FF + Trapezoidal Profile).
- Boilerplate is designed for easy extension and testing.
- Extensive TODO comments mark areas needing hardware-specific values.</content>
<parameter name="filePath">/Users/joshuang/code/ff503/robot-2026/turret_boilerplate_notes.md