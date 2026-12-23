package org.frogforce503.lib.logging.dashboardtuning;

import org.frogforce503.lib.logging.LoggedTunableNumber;
import org.frogforce503.lib.motorcontrol.FFConfig;

public class LoggedTunableFF {
    private FFConfig ffGains;

    private LoggedTunableNumber kS;
    private LoggedTunableNumber kV;
    private LoggedTunableNumber kA;
    private LoggedTunableNumber kG;

    public LoggedTunableFF(String dashboardKey, FFConfig defaultGains) {
        this.ffGains = defaultGains;

        kS = new LoggedTunableNumber(dashboardKey + "/kS", ffGains.kS());
        kV = new LoggedTunableNumber(dashboardKey + "/kV", ffGains.kV());
        kA = new LoggedTunableNumber(dashboardKey + "/kA", ffGains.kA());
        kG = new LoggedTunableNumber(dashboardKey + "/kG", ffGains.kG());
    }

    public void setTuningMode(boolean tuningMode) {
        kS.setTuningMode(tuningMode);
        kV.setTuningMode(tuningMode);
        kA.setTuningMode(tuningMode);
        kG.setTuningMode(tuningMode);
    }

    public boolean hasChanged() {
        return kS.hasChanged(this.hashCode()) || 
            kV.hasChanged(this.hashCode()) || 
            kA.hasChanged(this.hashCode()) || 
            kG.hasChanged(this.hashCode());
    }

    public FFConfig getFFConfig() {
        ffGains = new FFConfig(kS.get(), kG.get(), kV.get(), kA.get());
        return ffGains;
    }
}
