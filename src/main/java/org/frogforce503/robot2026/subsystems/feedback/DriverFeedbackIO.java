package org.frogforce503.robot2026.subsystems.feedback;

import org.littletonrobotics.junction.AutoLog;


public interface DriverFeedbackIO{

    @AutoLog
    public class DriverFeedbackIOInputs{
        DriverFeedbackIOData data = new DriverFeedbackIOData(0, 0, 0, 0, false, false, 0);
    }

    record DriverFeedbackIOData(
        int red,
        int green,
        int blue,
        int white,
        boolean rumble,
        boolean exampleDSBox,
        double current
    ){}

    public default void updateInputs(DriverFeedbackIOInputsAutoLogged inputs) {};

    public default void setColor(DriverFeedbackConstants constant) {};

    public default void getColor(int red, int green, int blue, int white) {};

    public default void setExampleDSBox(boolean warning) {};

    public default void setBrightness(double brightness) {};

    public default void rest() {};
}