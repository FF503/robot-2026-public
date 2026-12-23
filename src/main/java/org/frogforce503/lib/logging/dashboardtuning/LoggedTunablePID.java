package org.frogforce503.lib.logging.dashboardtuning;

import org.frogforce503.lib.logging.LoggedTunableNumber;
import org.frogforce503.lib.motorcontrol.PIDConfig;

public class LoggedTunablePID {
    private PIDConfig pidGains;

    private LoggedTunableNumber kP;
    private LoggedTunableNumber kI;
    private LoggedTunableNumber kD;

    public LoggedTunablePID(String dashboardKey, PIDConfig defaultGains) {
        this.pidGains = defaultGains;

        kP = new LoggedTunableNumber(dashboardKey + "/kP", pidGains.kP());
        kI = new LoggedTunableNumber(dashboardKey + "/kI", pidGains.kI());
        kD = new LoggedTunableNumber(dashboardKey + "/kD", pidGains.kD());
    }

    public void setTuningMode(boolean tuningMode) {
        kP.setTuningMode(tuningMode);
        kI.setTuningMode(tuningMode);
        kD.setTuningMode(tuningMode);
    }

    public boolean hasChanged() {
        return kP.hasChanged(this.hashCode()) || 
            kI.hasChanged(this.hashCode()) || 
            kD.hasChanged(this.hashCode());
    }

    public PIDConfig getPIDConfig() {
        pidGains = new PIDConfig(kP.get(), kI.get(), kD.get());
        return pidGains;
    }
}
