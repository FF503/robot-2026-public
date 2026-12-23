package org.frogforce503.robot2026.subsystems.climber;
import org.frogforce503.robot2026.Robot;
import org.frogforce503.robot2026.hardware.subsystemhardware.ClimberHardware;
import org.frogforce503.robot2026.subsystems.climber.climberhookio.ClimberHookIO;
import org.frogforce503.robot2026.subsystems.climber.climberhookio.ClimberHookIOInputsAutoLogged;
import org.littletonrobotics.junction.Logger;
import org.frogforce503.lib.logging.LoggedIdleModeOverride;
import com.revrobotics.spark.ClosedLoopSlot;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Climber extends SubsystemBase{

    ClimberHardware climberHardware = Robot.bot.getClimberHardware();

    // Hook
    private final ClimberHookIO hookIO;
    private final ClimberHookIOInputsAutoLogged hookInputs = new ClimberHookIOInputsAutoLogged();
    private final double hookMaxHeight;

    private double hookSetpoint;
    private boolean hookAtGoal = false;

    private boolean limitSwitchPressed = true;

    private LoggedIdleModeOverride hookCoast = new LoggedIdleModeOverride("Climber Hook", true);

    private Debouncer hookLimitSwitchDebouncer = new Debouncer(ClimberConstants.HOOK_LIMIT_SWITCH_DEBOUNCE_TIME);

    // Constructor
    public Climber(ClimberHookIO hookIO){
        this.hookIO= hookIO;
        this.hookMaxHeight = Robot.bot.getClimberHardware().maxHeight();
    }

    public void periodic(){
        hookIO.updateInputs(hookInputs);
    
        Logger.processInputs("Climber/Hook", hookInputs);

        // Updating if the hook reached its setpoint
        hookAtGoal = isHookAtHeight(hookSetpoint, ClimberConstants.HOOK_TOLERANCE);

        // Set brake modes using logged overrides
        if(hookCoast.shouldMotorBrake()){ 
            setHookBrakeMode(true);
        } else if (hookCoast.shouldMotorCoast()) {
            setHookBrakeMode(false);
        }

        limitSwitchPressed = hookLimitSwitchDebouncer.calculate(hookInputs.data.limitSwitchPressed());

        if(limitSwitchPressed){
            hookIO.resetEncoder();
        }

        // Logging outputs
        Logger.recordOutput("Climber/Hook/At Goal", hookAtGoal);
        Logger.recordOutput("Climber/Hook/Current Setpoint", hookSetpoint);
    }

    /* ---------------- Hook ---------------- */
    public double getHookHeight(){
        return hookInputs.data.position();
    }

    public void setHookPID(double kP, double kI, double kD, ClosedLoopSlot slot){
        hookIO.setPID(kP, kI, kD, slot);
    }

    public boolean isHookAtHeight(double height, double tolerance) {
        return MathUtil.isNear(height, getHookHeight(), tolerance);
    }

    public boolean getHookSwitch() {
        return limitSwitchPressed;
    }

    public boolean atHookMaxHeight() {
        return isHookAtHeight(hookMaxHeight, ClimberConstants.HOOK_TOLERANCE);
    }

    public void setHookHeight(double height){
        height = MathUtil.clamp(height, climberHardware.minHeight(), climberHardware.maxHeight());
        hookSetpoint = height;
        hookIO.runPosition(height);
    }

    public void setHookFeedforwardKg(double kG, ClosedLoopSlot slot){
        hookIO.setHookFeedForwardKg(kG, slot);
    }

    public void setHookFeedforwardKs(double kS, ClosedLoopSlot slot){
        hookIO.setHookFeedForwardKs(kS, slot); 
    }

    public void setHookBrakeMode(boolean brakeMode) {
        hookIO.setBrakeMode(brakeMode);
        hookCoast.updateIdleMode(!brakeMode);
    }

    /**
     * @param hookVolts Volts to run on hook (set to 0 if not running)
     */

    public void runVolts(double hookVolts) {
            hookIO.runVolts(hookVolts);
    }

    /**
     * @param hookOutput Percent to run on hook (set to 0 if not running)
     */

    public void runHookPercentOutput(double hookOutput) {
        hookIO.runOpenLoop(hookOutput);
    }

    /**
     * Run the hook with percent output, accounting for limits
     * @param hookOutput Percent to run on hook (set to 0 if not running)
     */
    public void runHookOutputWithLimits(double hookOutput) {
        if ((hookOutput < 0 && limitSwitchPressed) || (hookOutput > 0 && atHookMaxHeight())) {
            hookIO.stop();
        } else {
            hookIO.runOpenLoop(hookOutput);
        }
        
    }

    public void stopHook() {
        hookIO.stop();
    }
}