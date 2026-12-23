package org.frogforce503.robot2026.commands;

import org.frogforce503.robot2026.subsystems.climber.Climber;
import org.frogforce503.robot2026.subsystems.climber.ClimberConstants;
import java.util.Set;
import java.util.function.BooleanSupplier;

import org.frogforce503.robot2026.Robot;
import org.frogforce503.robot2026.planners.ShotPlanner;
import org.frogforce503.robot2026.subsystems.hood.Hood;
import org.frogforce503.robot2026.subsystems.hood.HoodConstants;
import org.frogforce503.robot2026.subsystems.indexer.Indexer;
import org.frogforce503.robot2026.subsystems.indexer.IndexerConstants;
import org.frogforce503.robot2026.subsystems.intake.Intake;
import org.frogforce503.robot2026.subsystems.intake.IntakeConstants;
import org.frogforce503.robot2026.subsystems.shooter.Shooter;
import org.frogforce503.robot2026.subsystems.shooter.ShooterConstants;
import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;

public class TeleOpCommands {
    private final Intake intake;
    private final Indexer indexer;
    public final Climber climber;
    private final Hood hood;
    private final Shooter shooter;
    private final ShotPlanner shotPlanner;

    private final Debouncer shooterAtGoalFilter = new Debouncer(0.2);

    private enum Presets{
        TRENCH_AUTON_SHOT, CLOSE_TO_HUB, TRENCH, TOWER, DEPOT, NEUTRAL_LOB, OPPOSING_LOB, SHOTPLANNER;
    }

    private Presets currentPreset = Presets.SHOTPLANNER;
    private Presets defaultPreset = Presets.SHOTPLANNER;

    private boolean isIntaking = false;

    public TeleOpCommands(Intake intake, Indexer indexer, Hood hood, Shooter shooter,Climber climber, ShotPlanner shotPlanner){
        this.intake = intake;
        this.indexer = indexer;
        this.hood = hood;
        this.shooter = shooter;
        this.shotPlanner = shotPlanner;
        this.climber = climber;  
    }

     //-------------------- PRESETS COMMANDS --------------------

    public void toggleTrench(){
        this.currentPreset = Presets.TRENCH;
        Logger.recordOutput("Current Preset", this.currentPreset);
    }

    public void togglePlanner(){
        this.currentPreset = Presets.SHOTPLANNER;
    }

    public void toggleDepot(){
        this.currentPreset = Presets.DEPOT;
        Logger.recordOutput("Current Preset", this.currentPreset);
    }

    public void toggleTower(){
        this.currentPreset = Presets.TOWER;
        Logger.recordOutput("Current Preset", this.currentPreset);
    }

    public void toggleNeutralLob(){
        this.currentPreset = Presets.NEUTRAL_LOB;
        Logger.recordOutput("Current Preset", this.currentPreset);
    }

    public void toggleOpposingLob(){
        this.currentPreset = Presets.OPPOSING_LOB;
        Logger.recordOutput("Current Preset", this.currentPreset);
    }

    public void toggleCloseToHub(){
        this.currentPreset = Presets.CLOSE_TO_HUB;
        Logger.recordOutput("Current Preset", this.currentPreset);
    }

    public void toggleTrenchAutonShot(){
        this.currentPreset = Presets.TRENCH_AUTON_SHOT;
        Logger.recordOutput("Current Preset", this.currentPreset);
    }

    public void toggleDefault(){
        this.currentPreset = defaultPreset;
        Logger.recordOutput("Current Preset", this.currentPreset);
    }

    public Command shootPreset(double hoodAngle, double shooterSpeed){
        return Commands.sequence(
            Commands.runOnce(()-> Logger.recordOutput("Current Preset", this.currentPreset)),
            Commands.runOnce(()->hood.setAngle(hoodAngle)),
            Commands.runOnce(()->shooter.setShooterVelocity(shooterSpeed)),
            Commands.waitSeconds(2).until(()->shooter.atGoal())
            // Commands.runOnce(()->this.currentPreset = defaultPreset)
        );
    }

    public Command shootPlanner(){
        return Commands.sequence(
            Commands.runOnce(()->hood.setAngle(this.shotPlanner.getHoodShootingAngle())),
            Commands.runOnce(()->shooter.setShooterVelocity(this.shotPlanner.getShooterSpeed())),
            Commands.waitSeconds(2).until(()->shooter.atGoal())
        );
    }

    //-------------------- SUBSYSTEM COMMANDS --------------------

    public Command intakeDown(){
        return Commands.runOnce(() -> intake.run(IntakeConstants.PIVOT_INTAKE,IntakeConstants.ROLLER_VELOCITY), intake);
    }

    public Command intakeAutonDown(){
        return Commands.runOnce(() -> intake.run(IntakeConstants.PIVOT_INTAKE,IntakeConstants.ROLLER_VELOCITY_AUTON), intake);
    }

    public Command intakeUp(){
        return Commands.sequence(
            Commands.runOnce(() -> intake.run(IntakeConstants.PIVOT_STOW, IntakeConstants.ROLLER_VELOCITY)),
            Commands.waitSeconds(0.5).until(()->intake.isPivotAtAngle(IntakeConstants.PIVOT_STOW, 5)),
            Commands.runOnce(() -> intake.stop(false, true))
        );
    }

    public Command intakeSpit(){
        return Commands.sequence(
            Commands.runOnce(() -> intake.run(IntakeConstants.PIVOT_STOW, IntakeConstants.ROLLER_VELOCITY))
        );
    }

    public Command intakeStop(){
        return Commands.sequence(
            Commands.runOnce(()-> intake.setRollerVelocity(IntakeConstants.ROLLER_IDLE), intake),
            Commands.waitSeconds(0.5).until(()->intake.isRollerAtVelocity(IntakeConstants.ROLLER_IDLE, 50)),
            Commands.runOnce(()-> intake.stop(false, true), intake),
            Commands.runOnce(() -> intake.setPivotPosition(IntakeConstants.PIVOT_IDLE), intake)
        );
    }

    public Command intakeReverse(){
        return Commands.sequence(
            Commands.runOnce(()-> intake.run(IntakeConstants.PIVOT_INTAKE, IntakeConstants.ROLLER_REVERSE_VELOCITY), intake)
            // Commands.waitSeconds(0.5).until(()->intake.isRollerAtVelocity(IntakeConstants.ROLLER_IDLE, 50)),
            // Commands.runOnce(()-> intake.run(IntakeConstants.PIVOT_INTAKE, IntakeConstants.ROLLER_ZERO), intake)
        );
    }

    public Command indexerOn(){
        return Commands.sequence(
            Commands.runOnce(()->indexer.setFastLaneVelocity(IndexerConstants.FASTLANE_INTAKE), indexer),
            Commands.runOnce(()->indexer.setCarWashVelocity(IndexerConstants.CARWASH_INTAKE), indexer)
        );
    }

    public Command indexOnly(){
        return Commands.sequence(
        Commands.runOnce(()-> indexer.setCarWashVelocity(IndexerConstants.CARWASH_INTAKE)),
        Commands.runOnce(()-> indexer.setFastLaneVelocity(IndexerConstants.FASTLANE_INTAKE))
        );
    }

    public Command indexerOff(){
        return Commands.sequence(
            Commands.runOnce(()->indexer.runVelocity(IndexerConstants.ZERO,IndexerConstants.ZERO), indexer)
        );
    }

    public Command indexerToSetpoint(){
        return Commands.defer(
            ()->{
                if(shooter.getShooterVelocity() > 1000){
                    return indexerOn();
                }else{
                    return indexerOff();
                }
            }, Set.of(indexer)
        );
    }

    public Command waitForCANRange(){
        return Commands.sequence(
            Commands.waitUntil(indexer::getFuelDetected),
            Commands.waitUntil(()-> !indexer.getFuelDetected())
        );
    }

    public Command unjamFull(){
        return Commands.runOnce(()->indexer.runVelocity(-IndexerConstants.CARWASH_INTAKE, -IndexerConstants.FASTLANE_INTAKE/2), indexer);
    }

    public Command unjamCarWash(){
        return Commands.runOnce(()->indexer.setCarWashVelocity(-IndexerConstants.CARWASH_INTAKE), indexer);
    }

    public Command shoot(){
        return Commands.defer(() -> {
            switch(currentPreset){
                case SHOTPLANNER:
                    return shootPlanner();
                case TOWER:
                    return shootPreset(HoodConstants.TOWER_ANGLE, ShooterConstants.TOWER_RPM);
                case DEPOT:
                    return shootPreset(HoodConstants.DEPOT_ANGLE, ShooterConstants.DEPOT_RPM);
                case NEUTRAL_LOB:
                    return shootPreset(HoodConstants.NEUTRAL_LOB_ANGLE, ShooterConstants.NEUTRAL_LOB_RPM);
                case OPPOSING_LOB:
                    return shootPreset(HoodConstants.OPPOSING_LOB_ANGLE, ShooterConstants.OPPOSING_LOB_RPM);
                case TRENCH:
                    return shootPreset(HoodConstants.TRENCH_ANGLE, ShooterConstants.TRENCH_RPM);
                case CLOSE_TO_HUB:
                    return shootPreset(HoodConstants.CLOSE_TO_HUB_ANGLE, ShooterConstants.CLOSE_TO_HUB_RPM);
                case TRENCH_AUTON_SHOT:
                    return shootPreset(HoodConstants.TRENCH_AUTON_SHOT_ANGLE, ShooterConstants.TRENCH_AUTON_SHOT_RPM);
                default:
                    return shootPlanner();
            }
        }, Set.of(shooter, hood));
        // return Commands.none();
    }

    public Command shooterOff(){
        return Commands.sequence(
            Commands.runOnce(()->hood.setAngle(0), hood),
            Commands.waitUntil(()->indexer.isAtFastLaneVelocity(IndexerConstants.ZERO, 500)),
            Commands.runOnce(shooter::stop, shooter)
        );
    }

    public Command rampUpShooter() {
        return Commands.runOnce(() -> shooter.setShooterVelocity(ShooterConstants.RAMP_UP_RPM), shooter);
    }

    public Command hoodOverride(){
        return Commands.sequence(
            Commands.runOnce(()->hood.setAngle(0), hood)
        );
    }

    public Command pivotPushFuelToShooter() {
        return Commands.sequence(
            // Commands.waitSeconds(IntakeConstants.PIVOT_PUSH_WAIT_TIME),
            // Commands.runOnce(() -> intake.run(IntakeConstants.PIVOT_PUSH_STEP_ONE, IntakeConstants.ROLLER_VELOCITY), intake),
            // Commands.waitSeconds(IntakeConstants.PIVOT_PUSH_TIME_DIFFERENCE),
            // Commands.runOnce(() -> intake.run(IntakeConstants.PIVOT_PUSH_STEP_TWO, IntakeConstants.ROLLER_VELOCITY), intake),
            // Commands.waitSeconds(IntakeConstants.PIVOT_PUSH_TIME_DIFFERENCE),
            // Commands.runOnce(() -> intake.run(IntakeConstants.PIVOT_PUSH_STEP_THREE, IntakeConstants.ROLLER_VELOCITY), intake)
            // Commands.waitSeconds(IntakeConstants.PIVOT_PUSH_WAIT_TIME),
            Commands.runOnce(() -> intake.run(IntakeConstants.PIVOT_STOW, IntakeConstants.ROLLER_IDLE), intake)
        );
    }

    public Command pivotAgitateFuel() {
        return Commands.repeatingSequence(
            Commands.runOnce(() -> intake.run(IntakeConstants.PIVOT_AGITATE_UP, IntakeConstants.ROLLER_ZERO), intake),
            Commands.waitSeconds(IntakeConstants.PIVOT_AGITATE_TIME_DIFFERENCE), 
            Commands.runOnce(() -> intake.run(IntakeConstants.PIVOT_AGITATE_DOWN, IntakeConstants.ROLLER_VELOCITY), intake),
            Commands.waitSeconds(IntakeConstants.PIVOT_AGITATE_TIME_DIFFERENCE)
        );

        // return Commands.runOnce(() -> intake.run(IntakeConstants.PIVOT_AGITATE_UP, IntakeConstants.ROLLER_ZERO), intake);
    }

    public Command runClimberHookUp(){
        return Commands.runOnce(()-> climber.runHookPercentOutput(ClimberConstants.HOOK_UP_POWER), climber);
    }

    public Command runClimberHookDown(){
        return Commands.runOnce(()-> climber.runHookPercentOutput(ClimberConstants.HOOK_DOWN_POWER), climber);
    }

    public Command stopHookClimber(){
        return Commands.runOnce(()-> climber.stopHook(), climber);
    }

    public Command raiseClimberHookToClimb() {
        return Commands.runOnce(() -> climber.setHookHeight(ClimberConstants.HOOK_RAISE_HEIGHT), climber);
    }

    public Command lowerClimberHookToClimb() {
        return Commands.runOnce(() -> climber.runHookPercentOutput(ClimberConstants.HOOK_UNCLIMB_POWER), climber)
            .andThen(Commands.waitUntil(() -> climber.getHookHeight() < ClimberConstants.HOOK_CLIMB_HEIGHT))
            .andThen(stopHookClimber());
    }

    public Command zeroClimberHook() {
        return runClimberHookDown()
            .andThen(Commands.waitUntil(() -> climber.isHookAtHeight(ClimberConstants.HOOK_ZERO_HEIGHT, ClimberConstants.HOOK_TOLERANCE)))
            .andThen(stopHookClimber());
    }

    public Command runClimberHookWithJoystick(CommandXboxController operator) {
        return Commands.defer(
            () -> Commands.runOnce(
                () -> climber.runHookOutputWithLimits(ClimberConstants.HOOK_MAX_JOYSTICK_POWER * -MathUtil.applyDeadband(operator.getLeftY(), Robot.bot.getDriveHardware().joystickDeadband()))
            ),
            Set.of(climber)
        );
    }

    //-------------------- HIGH LEVEL COMMANDS --------------------
    // --------------- Driver buttons --------------- 
    public Command driverLeftTriggerOnTrue(){
        return intakeDown().andThen(
            Commands.runOnce(() -> isIntaking = true)
        );
    }

    public Command driverLeftTriggerOnFalse(){
        return intakeStop().andThen(
            Commands.runOnce(() -> isIntaking = false)
        );
    }

    public Command driverRightTriggerWhileTrue(){
        return Commands.parallel(
            shoot().repeatedly(),
            indexerOn().repeatedly(),
            pivotAgitateFuel().onlyIf(() -> !isIntaking)
        );
    }

    public Command driverLeftBumperShotTuning() {
        return Commands.parallel(
            // shoot().repeatedly(),
            indexerOn().repeatedly(),
            pivotAgitateFuel().onlyIf(() -> !isIntaking)
        );
        // return Commands.none();
    }

    public Command driverRightTriggerOnFalse(){
        return Commands.sequence(
            indexerOff(),
            shooterOff(),
            Commands.runOnce(() -> currentPreset = defaultPreset) 
        );
    }

    public Command driverRightBumperOnTrue(){
        return Commands.none();
    }

    public Command driverRightBumperOnFalse(){
        return Commands.none();
    }

    public Command driverAOnTrue(){
        return Commands.none();
    }

    public Command driverAOnFalse(){
        return Commands.none();
    }

    public Command driverBOnTrue(){
        return Commands.none();
    }

    public Command driverBOnFalse(){
        return Commands.none();
    }

    public Command driverXOnTrue(){
        return Commands.none();
    }

    public Command driverXOnFalse(){
        return Commands.none();
    }

    public Command driverYOnTrue(){
        return Commands.none();
    }

    public Command driverYOnFalse(){
        return Commands.none();
    }
    // --------------- Operator buttons --------------- 
    public Command operatorLeftTriggerOnTrue(){
        return intakeSpit();
    }

    public Command operatorLeftTriggerOnFalse(){
        return intakeStop();
    }

    public Command operatorRightBumperOnTrue(){
        return intakeReverse();
    }

    public Command operatorRightBumperOnFalse(){
        return intakeStop();
    }
    
    public Command operatorRightTriggerOnTrue(){
        return unjamFull();
    }

    public Command operatorRightTriggerOnFalse(){
        return indexerToSetpoint();
    }
}
