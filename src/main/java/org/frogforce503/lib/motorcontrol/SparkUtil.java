package org.frogforce503.lib.motorcontrol;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.config.SignalsConfig;
import com.revrobotics.spark.config.SparkBaseConfig;

public class SparkUtil {
    // Standard signal configuration for velocity-controlled mechanisms (shooters, flywheels).
    // fast velocity updates and motor monitoring.
    public static void configureVelocitySignals(SignalsConfig signals) {
        signals
            // Fast updates for velocity control
            .primaryEncoderVelocityAlwaysOn(true)
            .primaryEncoderVelocityPeriodMs(20)      // 50 Hz? - matches robot loop i think
            
            // Motor monitoring
            .appliedOutputPeriodMs(20)               // Monitor output
            .outputCurrentPeriodMs(100)              // Watch current 
            .busVoltagePeriodMs(100)                 // Track battery voltage
            
            // Diagnostics
            .faultsAlwaysOn(true)
            .faultsPeriodMs(1000)                    // Once per second = 1000ms
            .motorTemperaturePeriodMs(1000)          
            .warningsAlwaysOn(true)
            .warningsPeriodMs(1000);                
    }
     
    // Standard signal configuration for position-controlled mechanisms (arms, elevators).
    // Includes both position and velocity tracking
    public static void configurePositionSignals(SignalsConfig signals) {
        signals 
            // Fast updates for position control
            .absoluteEncoderPositionAlwaysOn(true)
            .absoluteEncoderVelocityAlwaysOn(true)
            .primaryEncoderPositionAlwaysOn(true)
            .primaryEncoderVelocityAlwaysOn(true)
            
            // Motor monitoring
            .appliedOutputPeriodMs(20)
            .outputCurrentPeriodMs(100)
            .busVoltagePeriodMs(100)
            
            // PID tracking
            .iAccumulationAlwaysOn(true)
            
            // Diagnostics
            .faultsAlwaysOn(true)
            .faultsPeriodMs(1000)
            .motorTemperaturePeriodMs(1000)
            .warningsAlwaysOn(true)
            .warningsPeriodMs(1000);
    }
      
    
    // Minimal signal configuration for simple mechanisms (intakes, indexers).
    // Just current monitoring and basic stuff. 
    public static void configureMinimalSignals(SignalsConfig signals) {
        signals
            // Basic monitoring
            .primaryEncoderVelocityAlwaysOn(true)
            .primaryEncoderVelocityPeriodMs(20)
            .outputCurrentPeriodMs(100)              
            
            // Diagnostics
            .faultsAlwaysOn(true)
            .faultsPeriodMs(1000)
            .motorTemperaturePeriodMs(1000)
            .warningsAlwaysOn(true)
            .warningsPeriodMs(1000);
    }

     public static <C extends SparkBaseConfig> void optimizeSignals(C config, boolean hasAbsoluteEncoder, boolean hasExternalOrAlternateEncoder) {
        config
            .signals
                .absoluteEncoderPositionAlwaysOn(hasAbsoluteEncoder)
                .absoluteEncoderVelocityAlwaysOn(hasAbsoluteEncoder)
                .analogPositionAlwaysOn(false) // PLEASE uncomment if there's analog sensors attached to motor controller
                .analogVelocityAlwaysOn(false) // PLEASE uncomment if there's analog sensors attached to motor controller
                .analogVoltageAlwaysOn(false) // PLEASE uncomment if there's analog sensors attached to motor controller
                .externalOrAltEncoderPositionAlwaysOn(hasExternalOrAlternateEncoder)
                .externalOrAltEncoderVelocityAlwaysOn(hasExternalOrAlternateEncoder)
                .faultsAlwaysOn(true)
                .faultsPeriodMs(1000) // Updates once a second, faults don't need high update rate
                .iAccumulationAlwaysOn(true)
                .limitsPeriodMs(250) // Updates 4 times a second, PLEASE uncomment if there are limit switches attached to motor controller
                .motorTemperaturePeriodMs(1000) // Updates once a second, temperature doesn't need high update rate
                .primaryEncoderPositionAlwaysOn(true)
                .primaryEncoderVelocityAlwaysOn(true)
                .warningsAlwaysOn(true)
                .warningsPeriodMs(1000); // Updates once a second, warnings don't need high update rate
    }

    public static <S extends SparkBase, C extends SparkBaseConfig> void configure(S motor, C config, boolean burnFlash) {
        motor.configure(
            config,
            burnFlash ? ResetMode.kResetSafeParameters : ResetMode.kNoResetSafeParameters,
            burnFlash ? PersistMode.kPersistParameters : PersistMode.kNoPersistParameters);
    }

    
}
