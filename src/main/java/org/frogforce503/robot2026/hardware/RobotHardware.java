package org.frogforce503.robot2026.hardware;
import lombok.Getter;

import org.frogforce503.robot2026.hardware.subsystemhardware.DriveHardware;
import org.frogforce503.robot2026.hardware.subsystemhardware.FeedbackHardware;
import org.frogforce503.robot2026.hardware.subsystemhardware.IndexerHardware;
import org.frogforce503.robot2026.hardware.subsystemhardware.IntakeHardware;
import org.frogforce503.robot2026.hardware.subsystemhardware.VisionHardware;
import org.frogforce503.robot2026.hardware.subsystemhardware.TurretHardware;
import org.frogforce503.robot2026.hardware.subsystemhardware.HoodHardware;
import org.frogforce503.robot2026.hardware.subsystemhardware.ShooterHardware;
import org.frogforce503.robot2026.hardware.subsystemhardware.ClimberHardware;


public abstract class RobotHardware {
    
    @Getter protected ClimberHardware climberHardware;
    @Getter protected DriveHardware driveHardware;
    @Getter protected VisionHardware visionHardware;
    @Getter protected TurretHardware turretHardware;
    @Getter protected IndexerHardware carWashHardware;
    @Getter protected IndexerHardware fastLaneHardware;
    @Getter protected IntakeHardware intakeHardware;
    @Getter protected FeedbackHardware feedbackHardware;
    @Getter protected HoodHardware hoodHardware;
    @Getter protected ShooterHardware shooterHardware; 
}
