package org.frogforce503.robot2026.subsystems.feedback;

import org.frogforce503.robot2026.Robot;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANdleConfiguration;
import com.ctre.phoenix6.controls.SolidColor;
import com.ctre.phoenix6.hardware.CANdle;
import com.ctre.phoenix6.signals.RGBWColor;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.measure.Current;

public class DriverFeedbackIOPhoenix implements DriverFeedbackIO{
    private final CANdle candle;
    private final CANdleConfiguration config;

    private RGBWColor color = new RGBWColor();
    private boolean isRumbling = false;
    private boolean exampleDSBox;
    private int numLEDs;

    private final StatusSignal<Current> currentSignal;

    public DriverFeedbackIOPhoenix(){
        this.candle = new CANdle(Robot.bot.getFeedbackHardware().candleID());
        this.config = new CANdleConfiguration();
        this.currentSignal = candle.getOutputCurrent();

        //In Elastic, you can set open this boolean
        this.exampleDSBox = false;

        this.numLEDs = Robot.bot.getFeedbackHardware().numLEDs();

        candle.getConfigurator().apply(config);
    }

    public void updateInputs(DriverFeedbackIOInputs inputs){
        inputs.data = new DriverFeedbackIOData(
            color.Red, 
            color.Green, 
            color.Blue, 
            color.White,
            isRumbling,
            exampleDSBox,
            currentSignal.getValueAsDouble()
        );
    }

    @Override
    public void setColor(DriverFeedbackConstants constant){
        color = new RGBWColor(
            MathUtil.clamp(constant.getRed(),0, 255), 
            MathUtil.clamp(constant.getGreen(),0, 255), 
            MathUtil.clamp(constant.getBlue(),0, 255),
            MathUtil.clamp(constant.getWhite(), 0, 255)
        );

        candle.setControl(new SolidColor(0, numLEDs).withColor(color));
    }

    public void setExampleDSBox(boolean warning){
        exampleDSBox = warning;
    }
}