package org.frogforce503.lib.logging.dashboardtuning;

import org.frogforce503.lib.logging.LoggedTunableNumber;

import edu.wpi.first.math.trajectory.TrapezoidProfile;

public class LoggedTunableConstraints {
    private TrapezoidProfile.Constraints constraints;

    private LoggedTunableNumber maxVelocity;
    private LoggedTunableNumber maxAcceleration;

    public LoggedTunableConstraints(String dashboardKey, TrapezoidProfile.Constraints defaultConstraints) {
        this.constraints = defaultConstraints;

        maxVelocity = new LoggedTunableNumber(dashboardKey + "/Max Velocity", constraints.maxVelocity);
        maxAcceleration = new LoggedTunableNumber(dashboardKey + "/Max Acceleration", constraints.maxAcceleration);
    }

    public void setTuningMode(boolean tuningMode) {
        maxVelocity.setTuningMode(tuningMode);
        maxAcceleration.setTuningMode(tuningMode);
    }

    public boolean hasChanged() {
        return maxVelocity.hasChanged(this.hashCode()) || 
            maxAcceleration.hasChanged(this.hashCode());
    }

    public TrapezoidProfile.Constraints getConstraints() {
        return new TrapezoidProfile.Constraints(maxVelocity.get(), maxAcceleration.get());
    }

    public TrapezoidProfile getTrapezoidalProfile() {
        constraints = new TrapezoidProfile.Constraints(maxVelocity.get(), maxAcceleration.get());
        return new TrapezoidProfile(constraints);
    }
}
