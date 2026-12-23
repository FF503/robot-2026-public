package org.frogforce503.robot2026.subsystems.turret;

import org.frogforce503.lib.logging.LoggedIdleModeOverride;
import org.frogforce503.lib.logging.LoggedTracer;
import org.frogforce503.lib.logging.LoggedTunableNumber;
import org.frogforce503.lib.logging.dashboardtuning.LoggedTunableConstraints;
import org.frogforce503.lib.logging.dashboardtuning.LoggedTunableFF;
import org.frogforce503.lib.logging.dashboardtuning.LoggedTunablePID;
import org.frogforce503.robot2026.Robot;
import org.frogforce503.robot2026.hardware.subsystemhardware.TurretHardware;
import org.frogforce503.robot2026.subsystems.turret.io.TurretIO;
import org.frogforce503.robot2026.subsystems.turret.io.TurretIOInputsAutoLogged;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.RobotState;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Turret extends SubsystemBase {
    // Constants
    private TurretHardware turretHardware = Robot.bot.getTurretHardware();

    // IO
    private TurretIO turretIO;
    private TurretIOInputsAutoLogged inputs = new TurretIOInputsAutoLogged();

    // Control Scheme: Spark Max PID + WPILib Simple Motor FF + WPILib Trapezoidal Profile
    private SimpleMotorFeedforward feedforward = turretHardware.feedForwardConfig().getSimpleMotorFF();

    private TrapezoidProfile profile = new TrapezoidProfile(turretHardware.profileConstraints());

    private TrapezoidProfile.State setpointState = new TrapezoidProfile.State(TurretConstants.FACING_LEFT, 0);
    private TrapezoidProfile.State goalState = new TrapezoidProfile.State(TurretConstants.FACING_LEFT, 0);

    // Logic
    private boolean shouldRunProfile = false;
    private boolean inBrakeMode = true;
    private boolean atGoal = false;

    // Logging
    private LoggedIdleModeOverride coastModeOverride = new LoggedIdleModeOverride("Turret", true);
    private LoggedNetworkBoolean tuningModeOverride = new LoggedNetworkBoolean("/Tuning/Turret/Enable Tuning Mode", false);

    private LoggedTunablePID loggedPID = new LoggedTunablePID(
        "Turret/PID/kP", 
        turretHardware.slot0PIDConfig()
    );

    private LoggedTunableFF loggedFF = new LoggedTunableFF(
        "Turret/FF", 
        turretHardware.feedForwardConfig()
    );

    private LoggedTunableConstraints loggedProfileConstraints = new LoggedTunableConstraints(
        "Turret/Profile/Constraints",
        new TrapezoidProfile.Constraints(
            Units.radiansToDegrees(turretHardware.profileConstraints().maxVelocity),
            Units.radiansToDegrees(turretHardware.profileConstraints().maxAcceleration)
        )
    );

    private LoggedTunableNumber positionSetpoint = new LoggedTunableNumber(
        "Turret/Setpoint/Position Setpoint", 
        Units.radiansToDegrees(TurretConstants.FACING_LEFT)
    );

    public Turret(TurretIO turretIO) {
        this.turretIO = turretIO;

        // Initial Seeding of Relative Encoder from Absolute Encoder
        turretIO.updateInputs(inputs);
        seedRelativeEncoderFromAbsolute();
        Logger.processInputs("Turret/Inputs", inputs);

        coastModeOverride.updateIdleMode(false);

        setpointState = new TrapezoidProfile.State(inputs.data.relativePositionRads(), 0);
        goalState = new TrapezoidProfile.State(inputs.data.relativePositionRads(), 0);
    }

    @Override
    public void periodic() {
        LoggedTracer.reset();
        // IO Inputs
        turretIO.updateInputs(inputs);
        Logger.processInputs("Turret/Inputs", inputs);

        // At Goal Check
        atGoal = atAngle(goalState.position + turretHardware.robotToTurretZeroOffset(), TurretConstants.POSITION_TOLERANCE);

        // Control Loop
        if (shouldRunProfile) {
            // save last setpoint velocity before it updated by the profile
            double previousVelocity = setpointState.velocity;
            
            // update setpoint based on profile towards goal
            setpointState = profile.calculate(
                LoggedRobot.defaultPeriodSecs, 
                setpointState, 
                goalState
            );

            // Calculate Feedforward
            double simpleMotorFeedforwardOutput = feedforward.calculateWithVelocities(
                previousVelocity, 
                setpointState.velocity
            );
            Logger.recordOutput("Turret/Open Loop/Simple Motor FF Output", simpleMotorFeedforwardOutput);

            // Run Motor with Closed-Loop Position Control + Feedforward
            turretIO.runPosition(setpointState.position, simpleMotorFeedforwardOutput); // run closed-loop position control with simple motor feedforward
        }

        // Dashboard Overrides
        if (coastModeOverride.shouldMotorBrake()) {
            setIdleMode(true);
        } else if (coastModeOverride.shouldMotorCoast()) {
            setIdleMode(false);
        }

        // Dashboard Tuning
        setTuningMode(tuningModeOverride.get());

        if (tuningModeOverride.get()) {
            turretIO.setPIDSlot(0);

            if (loggedPID.hasChanged()) { // If any PID gain changed in the dashboard, update the Spark Max PID slot with new gains
                turretIO.setPID(
                    loggedPID.getPIDConfig().kP(),
                    loggedPID.getPIDConfig().kI(),
                    loggedPID.getPIDConfig().kD(),
                    0
                );
            }

            if (loggedFF.hasChanged()) { // If any FF gain changed in the dashboard, update the feedforward variable with new gains
                feedforward = loggedFF.getFFConfig().getSimpleMotorFF();
            }

             if (loggedProfileConstraints.hasChanged()) { // If profile loggedProfileConstraints changed in the dashboard, update the trapezoidal profile with new loggedProfileConstraints
                profile = new TrapezoidProfile(
                    new TrapezoidProfile.Constraints(
                        Units.degreesToRadians(loggedProfileConstraints.getConstraints().maxVelocity), 
                        Units.degreesToRadians(loggedProfileConstraints.getConstraints().maxAcceleration)
                    )
                );
             }

            if (RobotState.isEnabled() && positionSetpoint.hasChanged(positionSetpoint.hashCode())) { // If setpoints changed in the dashboard, update the goal state with new setpoints
                setGoal(Units.degreesToRadians(positionSetpoint.get()));
            }
        }

        // Logging Outputs
        Logger.recordOutput("Turret/Running Closed Loop", shouldRunProfile);
        Logger.recordOutput("Turret/Closed Loop/Setpoint Position", setpointState.position);
        Logger.recordOutput("Turret/Closed Loop/Setpoint Velocity", setpointState.velocity);
        Logger.recordOutput("Turret/Closed Loop/Goal Position", goalState.position);
        Logger.recordOutput("Turret/Closed Loop/Goal Velocity", goalState.velocity);
        Logger.recordOutput("Turret/Current voltage", inputs.data.currentAmps());

        Logger.recordOutput("Turret/At Goal", atGoal);
        Logger.recordOutput("Turret/In Brake Mode", inBrakeMode);
        Logger.recordOutput("Turret/Current Command", getCurrentCommand() == null ? "None" : getCurrentCommand().getName());
        
        LoggedTracer.record("Turret");
    }

    /****************************** PUBLIC METHODS ******************************/
    /**
     * Turret angle is zero when facing forward (intake side). 
     * Angle ranges from 0 to 2π radians (0 to 360 degrees).
     * @return The current angle of the turret in radians RELATIVE TO THE ROBOT. 
     */
    public double getAngle() {
        double turretAngleRelativeToRobot = (inputs.data.relativePositionRads() + turretHardware.robotToTurretZeroOffset());
        turretAngleRelativeToRobot %= Units.degreesToRadians(360); // wrap around to within 0-360 degrees
        return  turretAngleRelativeToRobot;
    }

    /**
     * @return The current velocity of the turret in radians per second.
     */
    public double getVelocity() {
        return inputs.data.velocityRadsPerSec();
    }

    /**
     * Set the Turret goal state with position in radians and velocity as 0 radians per second.
     * 
     * @param angleRads The goal angle of the turret in radians RELATIVE TO THE ROBOT.
     */
    public void setGoal(double angleRads) {
        setGoal(angleRads, 0);
    }

    /**
     * Set the Turret goal state with position in radians and velocity in radians per second.
     * 
     * @param angleRads The goal angle of the turret in radians RELATIVE TO THE ROBOT.
     * @param velocityRadsPerSec The goal velocity of the turret in radians per second.
     */
    public void setGoal(double angleRads, double velocityRadsPerSec) {
        shouldRunProfile = true;

        // Goal angle relative to the robot's zero -> relative to the turret's physical zero
        angleRads -= turretHardware.robotToTurretZeroOffset();
        // Wrap goal angle from -180 to 180 degrees
        angleRads = MathUtil.inputModulus(angleRads, Units.degreesToRadians(-180), Units.degreesToRadians(180));

        goalState.position = nearestTurretAngleToGoal(inputs.data.relativePositionRads(), angleRads);

        // if (goalState.position >= inputs.data.relativePositionRads() && velocityRadsPerSec > 0) {
        //     goalState.velocity = velocityRadsPerSec;
        // } else if (goalState.position <= inputs.data.relativePositionRads() && velocityRadsPerSec < 0){
        //     goalState.velocity = velocityRadsPerSec;
        // } else {
        //     goalState.velocity = 0;
        // }
    }

    /**
     * Run the turret in percent output mode.
     * @param percentOutput The percent output to run the turret at (-1.0 to 1.0).
     */
    public void runPercentOutput(double percentOutput) {
        shouldRunProfile = false; // disable closed-loop control when running open-loop control like percent output
        turretIO.runPercentOutput(percentOutput);
    }

    /**
     * Run the turret in voltage mode.
     * @param voltage The voltage to run the turret at.
     */
    public void runVoltage(double voltage) {
        shouldRunProfile = false; // disable closed-loop control when running open-loop control like voltage
        turretIO.runVoltage(voltage);
    }

    /**
     * Stop the turret motor.
     */
    public void stop() {
        shouldRunProfile = false;
        turretIO.stop();
    }

    /**
     * Set the turret's idle mode to either brake or coast. In brake mode, the turret will resist being moved when no power is applied. In coast mode, the turret will freely move when no power is applied.
     * @param brakeMode true to set the turret to brake mode, false to set it to coast mode.
    */
    public void setIdleMode(boolean brakeMode) {
        turretIO.setBrakeMode(brakeMode);
        coastModeOverride.updateIdleMode(!brakeMode);
        inBrakeMode = brakeMode;
    }

    /**
     * Check if the turret is at a given position within a tolerance.
     * @param targetAngleRads 
     * @param toleranceRads
     * @return True if the turret is at the target position within the tolerance, false otherwise.
     */
    public boolean atAngle(double targetAngleRads, double toleranceRads) {
        return Math.abs(getAngle() - targetAngleRads) <= toleranceRads;
    }

    /**
     * Check if the turret is at a given velocity within a tolerance.
     * @param targetVelocityRadsPerSec 
     * @param toleranceRadsPerSec
     * @return True if the turret is at the target velocity within the tolerance, false otherwise.
     */
    public boolean atVelocity(double targetVelocityRadsPerSec, double toleranceRadsPerSec) {
        return Math.abs(getVelocity() - targetVelocityRadsPerSec) <= toleranceRadsPerSec;
    }

    /**
     * @return True if the turret is at the goal position and velocity, false otherwise.
     */
    public boolean atGoal() {
        return atGoal;
    }

    /**
     * If the current absolute encoder position only has 
     * one possible turret position within the turret's rotation range, 
     * seed the relative encoder. 
     * Additionally, if the absolute encoder is within a wrap-around region, don't seed.
     */
    public void seedRelativeEncoderFromAbsolute() {
        double absoluteEncoderPosition = inputs.data.absolutePositionRads();

        if ( // If the absolute encoder is near a wrap-around point, don't seed to prevent destructive turret behavior
            MathUtil.isNear(Units.rotationsToRadians(0.5), absoluteEncoderPosition, TurretConstants.ABS_ENCODER_WRAP_AROUND_RANGE) ||
            MathUtil.isNear(Units.rotationsToRadians(-0.5), absoluteEncoderPosition, TurretConstants.ABS_ENCODER_WRAP_AROUND_RANGE)
        ) {
            return;
        }

        double totalRotationRangeRads = turretHardware.positiveRotationRange() - turretHardware.negativeRotationRange();
        int totalRotationRangeRotations = (int) (totalRotationRangeRads/Units.degreesToRadians(360));

        boolean foundPotentialPosition = false;
        double potentialRelativePosition = inputs.data.relativePositionRads(); // Potential turret position within rotation range corresponding to absolute encoder measurement

        for (int i = -totalRotationRangeRotations; i <= totalRotationRangeRotations; i++) {
            if (
                absoluteEncoderPosition + (i * Units.degreesToRadians(360)) >= turretHardware.negativeRotationRange() &&
                absoluteEncoderPosition + (i * Units.degreesToRadians(360)) <= turretHardware.positiveRotationRange()
            ) {
                if (foundPotentialPosition) { // if we already found a potential position, then there are multiple possible positions and that's bad
                    return;
                } else {
                    potentialRelativePosition = absoluteEncoderPosition + (i * Units.degreesToRadians(360));
                    foundPotentialPosition = true;
                }
            }
        }

        turretIO.setRelativeEncoderPosition(potentialRelativePosition);
        inputs.data = new TurretIO.TurretIOData(
            inputs.data.connected(),
            potentialRelativePosition,
            inputs.data.absolutePositionRads(),
            inputs.data.velocityRadsPerSec(),
            inputs.data.appliedVoltage(),
            inputs.data.currentAmps(),
            inputs.data.tempCelsius()
        );
    }

    /****************************** PRIVATE METHODS ******************************/
    private void setTuningMode(boolean tuning) {
        loggedPID.setTuningMode(tuning);
        loggedFF.setTuningMode(tuning);
        loggedProfileConstraints.setTuningMode(tuning);
        positionSetpoint.setTuningMode(tuning);
    }
    
    /**
     * Find the nearest equivalent relative encoder position to the goal angle, given the current relative encoder position.
     * The method makes sure the goal relative encoder position is within the negative and positive rotation range.
     * 
     * @param relativePositionRads current relative encoder position in radians relative to the turret's physical zero
     * @param goalAngleRads desired turret position in radians relative to the turret's physical zero
     * @return the nearest equivalent relative encoder position to the goal angle in radians within the turret's rotation range
     */
    private double nearestTurretAngleToGoal(double relativePositionRads, double goalAngleRads) {
        double totalRotationRangeRads = turretHardware.positiveRotationRange() - turretHardware.negativeRotationRange();
        int totalRotationRangeRotations = (int) (totalRotationRangeRads/Units.degreesToRadians(360));
        
        double bestCandidateSetpoint = MathUtil.clamp(goalAngleRads, turretHardware.negativeRotationRange(), turretHardware.positiveRotationRange()); 

        for (int i = -totalRotationRangeRotations; i <= totalRotationRangeRotations; i++) { // check every 360 degree interval within the turret's rotation range
            double candidateSetpoint = goalAngleRads + (i * Units.degreesToRadians(360)); // equivalent angle candidate within current interval

            if (candidateSetpoint < turretHardware.negativeRotationRange() ||
                candidateSetpoint > turretHardware.positiveRotationRange()
            ) {
                continue; // skip candidate if it's outside the turret's rotation range
            }

            if (Math.abs(candidateSetpoint - relativePositionRads) < Math.abs(bestCandidateSetpoint - relativePositionRads)) {
                bestCandidateSetpoint = candidateSetpoint;
            }
        }

        return bestCandidateSetpoint;
    }
}
