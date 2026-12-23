package org.frogforce503.robot2026.subsystems.intake;

import org.frogforce503.robot2026.Robot;
import org.frogforce503.robot2026.hardware.subsystemhardware.IntakeHardware;
import org.frogforce503.robot2026.subsystems.intake.pivotIO.IntakePivotIO;
import org.frogforce503.robot2026.subsystems.intake.pivotIO.IntakePivotIOInputsAutoLogged;
import org.frogforce503.robot2026.subsystems.intake.rollerIO.IntakeRollerIO;
import org.frogforce503.robot2026.subsystems.intake.rollerIO.IntakeRollerIOInputsAutoLogged;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;
import org.littletonrobotics.junction.Logger;

import com.revrobotics.spark.ClosedLoopSlot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.trajectory.TrapezoidProfile.State;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import lombok.Getter;
import lombok.Setter;

public class Intake extends SubsystemBase{
    // Constants
    private final IntakeHardware intakeHardware = Robot.bot.getIntakeHardware();

    // -------------------------- PIVOT --------------------------
    // IO
    private final IntakePivotIO pivotIO;
    private final IntakePivotIOInputsAutoLogged pivotInputs = new IntakePivotIOInputsAutoLogged();

    // Control Scheme: Spark Max PID + WPILib Trapezoidal Profile
    @Getter @Setter private TrapezoidProfile pivotProfile;
    private ArmFeedforward pivotFeedforward;

    private State pivotSetpointState = new State(IntakeConstants.PIVOT_INTAKE, 0.0);
    private State pivotGoalState = new State(IntakeConstants.PIVOT_INTAKE, 0.0);
    private State previousPivotState = new State(IntakeConstants.PIVOT_INTAKE, 0.0);

    // Logic
    private boolean shouldPivotRunProfile = false;
    private boolean pivotAtGoal = false;
    private LoggedNetworkBoolean pivotCoast = new LoggedNetworkBoolean("Intake/Pivot/Coast",false);
    
    // -------------------------- ROLLER --------------------------
    // IO
    private final IntakeRollerIO rollerIO;
    private final IntakeRollerIOInputsAutoLogged rollerInputs = new IntakeRollerIOInputsAutoLogged();

    // Control Scheme: Spark Max PID
    private SlewRateLimiter rollerRateLimiter = new SlewRateLimiter(intakeHardware.rollerMaxAcceleration(), intakeHardware.rollerMaxDeceleration(), IntakeConstants.ROLLER_ZERO);
    private double rollerGoalVelocity = IntakeConstants.ROLLER_ZERO;
    private double rollerSetpointVelocity = IntakeConstants.ROLLER_ZERO;

    // Logic
    private boolean shouldRollerRunVelocity = false;
    private boolean rollerAtGoal = false;
    private LoggedNetworkBoolean rollerCoast = new LoggedNetworkBoolean("Intake/Roller/Coast",false);

    public Intake(IntakePivotIO pivotIO , IntakeRollerIO rollerIO){
        this.pivotIO = pivotIO;
        this.rollerIO = rollerIO;

        pivotProfile = new TrapezoidProfile(
            new TrapezoidProfile.Constraints(
                intakeHardware.pivotMaxVelocity(),
                intakeHardware.pivotMaxAcceleration()
            )
        );

        pivotFeedforward = new ArmFeedforward(0, intakeHardware.feedForwardConfig().kG(), intakeHardware.feedForwardConfig().kV());
    }

    public void periodic() {
        pivotIO.updateInputs(pivotInputs);
        rollerIO.updateInputs(rollerInputs);
      
        Logger.processInputs("Intake/Pivot", pivotInputs);
        Logger.processInputs("Intake/Roller", rollerInputs);

        //Updating atGoal
        rollerAtGoal = isRollerAtVelocity(rollerGoalVelocity, IntakeConstants.ROLLER_VELOCITY_TOLERANCE);
        pivotAtGoal = isPivotAtAngle(pivotGoalState.position, IntakeConstants.PIVOT_POSITION_TOLERANCE);

        // Update pivot profile
        if (shouldPivotRunProfile && !pivotAtGoal) {
            // pivotCoast.set(false);
            previousPivotState = pivotSetpointState;
            pivotSetpointState = pivotProfile.calculate(LoggedRobot.defaultPeriodSecs, pivotSetpointState, pivotGoalState);
            pivotIO.runPosition(
                pivotSetpointState.position,
                pivotFeedforward.calculateWithVelocities(
                    previousPivotState.position*Math.PI/180,
                    previousPivotState.velocity*Math.PI/180,
                    pivotSetpointState.velocity*Math.PI/180
                )
            );
            
            
        }else{
            // pivotCoast.set(false); //normally set to true, set to false for testing.
            shouldPivotRunProfile = false;
            
            pivotSetpointState = new State(getPivotPosition(),0.0);
        }

        if(pivotCoast.get()){
            pivotIO.setBrakeMode(false);
        }else{
            pivotIO.setBrakeMode(true);
        }

        if(rollerCoast.get()){
            rollerIO.setBrakeMode(false);
        }else{
            rollerIO.setBrakeMode(true);
        }

        // if(shouldPivotRunProfile && !pivotAtGoal){
        //     pivotIO.runPosition(pivotGoalState.position, pivotFeedforward.calculate(pivotInputs.data.position()*Math.PI/180, pivotInputs.data.velocity()*Math.PI/180));
        // }else{
        //     shouldPivotRunProfile = false;
        //     pivotIO.stop();
        // }

        // Run velocity mode unless requested to stop
        if (shouldRollerRunVelocity) {
            rollerSetpointVelocity = rollerRateLimiter.calculate(rollerGoalVelocity);
            rollerIO.runVelocity(rollerSetpointVelocity);
            // rollerIO.runVelocity(rollerGoalVelocity);
        } else {
            // Reset setpoint
            rollerSetpointVelocity = 0.0;
        }

        // Logging Outputs
        Logger.recordOutput("Intake/Pivot/Profile/Setpoint Position", pivotSetpointState.position);
        Logger.recordOutput("Intake/Pivot/Profile/Goal Position", pivotGoalState.position);
        Logger.recordOutput("Intake/Pivot/At Goal", pivotAtGoal);

        Logger.recordOutput("Intake/Roller/Setpoint Velocity", rollerSetpointVelocity);
        Logger.recordOutput("Intake/Roller/Goal Velocity", rollerGoalVelocity);
        Logger.recordOutput("Intake/Roller/At Goal", rollerAtGoal);

        // Record cycle time
        // Logger.recordOutput("IntakePivot/CycleTime", System.nanoTime());
        // Record cycle time
        // LoggedTracer.record("IntakeRoller");
    }

    // -------------------------- ROLLER METHODS --------------------------
    public double getRollerVelocity() {
        return rollerInputs.leaderData.velocity();
    }

    public void setRollerPID(double kP, double kI, double kD, ClosedLoopSlot slot) {
        rollerIO.setPID(kP, kI, kD, slot);
    }

    public void setRollerFeedforward(double kV, ClosedLoopSlot slot) {
        rollerIO.setFeedforward(kV, slot);
    }

    public void setRollerVelocity(double velocity) {
        this.shouldRollerRunVelocity = true;
        this.rollerGoalVelocity = velocity;
    }

    public boolean isRollerAtVelocity(double velocityRadPerSec, double tolerance) {
        return MathUtil.isNear(velocityRadPerSec, getRollerVelocity(), tolerance);
    }

    public void setRollerRateLimits(double posAcceleration, double negAcceleration) {
        rollerRateLimiter = new SlewRateLimiter(posAcceleration, negAcceleration, getRollerVelocity());
    }
    
    // -------------------------- PIVOT METHODS --------------------------
    public double getPivotPosition() {
        return pivotInputs.data.position();
    }

    public double getPivotVelocity() {
        return pivotInputs.data.velocity();
    }

    public void setPivotPID(double kP, double kI, double kD, ClosedLoopSlot slot) {
        pivotIO.setPID(kP, kI, kD, slot);
    }

    public void setPivotFeedforward(double kCos, double kV, ClosedLoopSlot slot) {
        pivotFeedforward = new ArmFeedforward(0, kCos, kV);
    }

    public void setPivotPosition(double angle) {
        this.shouldPivotRunProfile = true;
        this.pivotGoalState = new State(angle,0);
    }

    public boolean isPivotAtAngle(double angleRad, double tolerance) {
        return MathUtil.isNear(angleRad, getPivotPosition(), tolerance);
    }

    // -------------------------- COMBINED INTAKE METHODS --------------------------

    /**
     * Runs the intake subsystem
     * @param pivotAngle The angle, in radians, to set the pivot to
     * @param rollerVelocity The speed, in rad/s, to set the roller to
     */
    public void run(double pivotAngle, double rollerVelocity){
        setPivotPosition(pivotAngle);
        setRollerVelocity(rollerVelocity);
    }

    /**
     * 
     * @param pivotVolts Volts to run on pivot (set to 0 if not running)
     * @param rollerVolts Volts to run on roller (set to 0 if not running)
     */
    public void runVolts(double pivotVolts, double rollerVolts) {
        this.shouldPivotRunProfile = false;
        pivotIO.runVoltage(pivotVolts);
        
        this.shouldRollerRunVelocity = false;
        rollerIO.runVoltage(rollerVolts);
    }

    /**
     * 
     * @param pivotOutput Percent to run on pivot (set to 0 if not running)
     * @param rollerOutput Percent to run on roller (set to 0 if not running)
     */
    public void runPercentOutput(double pivotOutput, double rollerOutput) {
        this.shouldPivotRunProfile = false;
        pivotIO.runPercentOutput(pivotOutput);

        this.shouldRollerRunVelocity = false;
        rollerIO.runPercentOutput(rollerOutput);
    }

    /**
     * @param pivot Brakes the pivot if true
     * @param roller Brakes the roller if true
     */
    public void setBrakeMode(boolean pivot, boolean roller) {
        if (pivot)
            this.shouldPivotRunProfile = false;
            pivotIO.setBrakeMode(pivot);

        if (roller)
            this.shouldRollerRunVelocity = false;
            rollerIO.setBrakeMode(roller);
    }

    /**
     * @param pivot Stops the pivot if true
     * @param roller Stops the roller if true
     */
    public void stop(boolean pivot, boolean roller) {
        if (pivot)
            pivotIO.stop();

        if (roller)
            this.rollerGoalVelocity = 0.0;
            rollerIO.stop();
    }
}
