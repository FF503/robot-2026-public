package org.frogforce503.robot2026.subsystems.indexer;


import org.frogforce503.lib.logging.LoggedTracer;

import static edu.wpi.first.units.Units.Inch;

import org.frogforce503.lib.logging.LoggedIdleModeOverride;
import org.frogforce503.lib.motorcontrol.FFConfig;
import org.frogforce503.robot2026.Robot;
import org.frogforce503.robot2026.hardware.subsystemhardware.IndexerHardware;
import org.frogforce503.robot2026.subsystems.indexer.io.IndexerIO;
import org.frogforce503.robot2026.subsystems.indexer.io.IndexerIOInputsAutoLogged;
import org.littletonrobotics.junction.Logger;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.FovParamsConfigs;
import com.ctre.phoenix6.configs.ProximityParamsConfigs;
import com.ctre.phoenix6.hardware.CANrange;
import com.revrobotics.spark.ClosedLoopSlot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.filter.Debouncer.DebounceType;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Indexer extends SubsystemBase{
    private final IndexerIO carWashIO;
    private final IndexerIO fastLaneIO;

    private final IndexerIOInputsAutoLogged carWashInputs = new IndexerIOInputsAutoLogged();
    private final IndexerIOInputsAutoLogged fastLaneInputs = new IndexerIOInputsAutoLogged();

    private IndexerHardware fastLaneHardware = Robot.bot.getFastLaneHardware();

    //debouncer
    private boolean fuelDetected = false;
    private final Debouncer ballDebouncer = new Debouncer(1.0, DebounceType.kFalling);

    //jam logic
    private boolean isJamming = false;
    private final Debouncer jamDebouncer = new Debouncer(1, DebounceType.kRising);

    // CANrange
    private final CANrange indexerCanRange;
    private final StatusSignal<Distance> canRangeDistance;
    private final StatusSignal<Boolean> canRangeDetection;

    private final Debouncer fastLaneCurrentFilter = new Debouncer(0.2);
    public boolean indexerIdling = false;

    // Control
    private boolean carWashAtGoal = false;
    private boolean fastLaneAtGoal = false;

    private double carWashGoalVelocity = 0;
    private double fastLaneGoalVelocity = 0;

    private LoggedIdleModeOverride carWashCoast = new LoggedIdleModeOverride("Indexer/Car Wash", false);
    private LoggedIdleModeOverride fastLaneCoast = new LoggedIdleModeOverride("Indexer/Fast Lane", false);
    
    public Indexer(IndexerIO carWashIO, IndexerIO fastLaneIO) {
        this.carWashIO = carWashIO;
        this.fastLaneIO = fastLaneIO;

        this.indexerCanRange = new CANrange(fastLaneHardware.CANRangeId());

        //Configure CANRange
        FovParamsConfigs canRangeFOV = new FovParamsConfigs()
            .withFOVRangeX(fastLaneHardware.fovX())
            .withFOVRangeY(fastLaneHardware.fovY());
        ProximityParamsConfigs canRangeProximity = new ProximityParamsConfigs()
            .withMinSignalStrengthForValidMeasurement(fastLaneHardware.minSignalStrength())
            .withProximityThreshold(fastLaneHardware.proximityThreshold())
            .withProximityHysteresis(IndexerConstants.CANRANGE_PROXIMITY_HYSTERESIS);

        indexerCanRange.getConfigurator().apply(canRangeFOV);
        indexerCanRange.getConfigurator().apply(canRangeProximity);

        this.canRangeDistance = indexerCanRange.getDistance();
        this.canRangeDetection = indexerCanRange.getIsDetected();

        carWashIO.updateInputs(carWashInputs);
        fastLaneIO.updateInputs(fastLaneInputs);

        setCarWashBrakeMode(true);
        setFastLaneBrakeMode(false);
    }

    
    public void periodic() {
        LoggedTracer.reset();
        refreshSignals();

        carWashIO.updateInputs(carWashInputs);
        fastLaneIO.updateInputs(fastLaneInputs);

        Logger.processInputs("Indexer/Car Wash", carWashInputs);
        Logger.processInputs("Indexer/Fast Lane", fastLaneInputs);

        if (carWashCoast.shouldMotorCoast()) {
            setCarWashBrakeMode(false);
        } else if (carWashCoast.shouldMotorBrake()) {
            setCarWashBrakeMode(true);
        }

        if (fastLaneCoast.shouldMotorCoast()) {
            setFastLaneBrakeMode(false);
        } else if (fastLaneCoast.shouldMotorBrake()) {
            setFastLaneBrakeMode(true);
        }

        indexerIdling = fastLaneCurrentFilter.calculate(fastLaneInputs.data.CurrentAmps() > 50.0);

        Logger.recordOutput("Indexer/Car Wash/At Goal", carWashAtGoal);
        Logger.recordOutput("Indexer/Fast Lane/At Goal", fastLaneAtGoal);
        Logger.recordOutput("Indexer/Car Wash/Goal Velocity", carWashGoalVelocity); 
        Logger.recordOutput("Indexer/Fast Lane/Goal Velocity", fastLaneGoalVelocity);

        indexerIdling = fastLaneCurrentFilter.calculate(fastLaneInputs.data.CurrentAmps() > 50.0);
        fuelDetected = fuelDetected();
        isJamming = checkJamming();

        // Log CANrange
        Logger.recordOutput("Indexer/CANrange/DistanceMeters", canRangeDistance.getValue());
        Logger.recordOutput("Indexer/CANrange/Fuel Detected", fuelDetected);
        Logger.recordOutput("Indexer/CANrange/Is Jamming", isJamming);

        // Record cycle time
        LoggedTracer.record("Indexer");
    }

    // ------------------ CAR WASH -------------------

    //Getters
    public double getCarWashVelocity() {
        return carWashInputs.data.velocity(); 
    }

    public boolean isAtCarWashVelocity(double velocity, double tolerance) {
        return MathUtil.isNear(velocity, getCarWashVelocity(), tolerance);
    }
    
    // Actions
    public void setCarWashPID(double kP, double kI, double kD, ClosedLoopSlot slot) {
        carWashIO.setPID(kP, kI, kD, slot);
    }

    public void stopCarWash() {
        carWashIO.stop();
    }

    public void setCarWashFeedforward(FFConfig feedforward, int slot) {  //set different kV for motor in IndexerHardware
        carWashIO.setFeedForward(feedforward, slot);
    }

    public void setCarWashVelocity(double carWashVelocity) { 
        double carWashClampedVelocity = MathUtil.clamp(carWashVelocity, -IndexerConstants.MAX_MOTOR_SPEED, IndexerConstants.MAX_MOTOR_SPEED);
       carWashIO.runVelocity(carWashClampedVelocity);
       carWashGoalVelocity = carWashClampedVelocity;
    }

    public void setCarWashBrakeMode(boolean carWashBrake) {
        carWashIO.setBrakeMode(carWashBrake);
        carWashCoast.updateIdleMode(!carWashBrake);
    }
 
    // ------------------ FAST LANE -------------------

    //Getters
    public double getFastLaneVelocity() {
        return fastLaneInputs.data.velocity();
    }

    public boolean isAtFastLaneVelocity(double velocity, double tolerance) {
        return MathUtil.isNear(velocity, getFastLaneVelocity(), tolerance);
    }

    //Actions
    public void setFastLanePID(double kP, double kI, double kD, ClosedLoopSlot slot) {
        fastLaneIO.setPID(kP, kI, kD, slot);
    }

    public void stopFastLane() {
        fastLaneIO.stop();
    }

     public void setFastLaneFeedForward(FFConfig feedforward, int slot) {
        fastLaneIO.setFeedForward(feedforward, slot);
    }

    public void setFastLaneVelocity(double fastLaneVelocity) {
        double fastLaneClampedVelocity = MathUtil.clamp(fastLaneVelocity, -IndexerConstants.MAX_MOTOR_SPEED, IndexerConstants.MAX_MOTOR_SPEED);
       fastLaneIO.runVelocity(fastLaneClampedVelocity);
       fastLaneGoalVelocity = fastLaneClampedVelocity;
    }

    public void setFastLaneBrakeMode(boolean fastLaneBrake) {
        fastLaneIO.setBrakeMode(fastLaneBrake);
        fastLaneCoast.updateIdleMode(!fastLaneBrake);
    }

    // ------------------ CANRANGE -------------------

    private void refreshSignals(){
        canRangeDistance.refresh();
        canRangeDetection.refresh();
    }

    private boolean fuelDetected() {
        boolean raw = canRangeDetection.getValue();
        return ballDebouncer.calculate(raw);
    }

    public boolean getFuelDetected() {
        return fuelDetected;
    }

    private boolean checkJamming() {
        return fuelDetected && indexerIdling;
    }

    public double getCANrangeDistance() {
       return canRangeDistance.getValue().in(Inch);
    }

    public boolean isJamming(){
        return isJamming;
    }

    // -------------------- BOTH --------------------

    //Getters
     public boolean isBothAtVelocity(double velocity, double tolerance) {
        return isAtCarWashVelocity(velocity, tolerance) && isAtFastLaneVelocity(velocity, tolerance);
    }

    //Actions
    public void runVolts(double carWashVolts, double fastLaneVolts) {
        carWashIO.runVolts(carWashVolts);
        fastLaneIO.runVolts(fastLaneVolts);
    }

    public void runPercentOutput(double carWashOutput, double fastLaneOutput) {
        carWashIO.runPercentOutput(carWashOutput);
        fastLaneIO.runPercentOutput(fastLaneOutput);
    }

    public void runVelocity(double carWashSpeed, double fastLaneSpeed) {
        setCarWashVelocity(carWashSpeed);
        setFastLaneVelocity(fastLaneSpeed);
    }

    public void setBrakeMode(boolean carWashEnabled, boolean fastLaneEnabled) {
        carWashIO.setBrakeMode(carWashEnabled);
        fastLaneIO.setBrakeMode(fastLaneEnabled);   
    }
}