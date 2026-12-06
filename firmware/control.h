//#############################################################################
// control.h  -  FULL-SCALE version (400 V, 1 kW) for Typhoon HIL and the 1 kW board
//               settings for the two-phase interleaved boost converter
//               LAUNCHXL-F28379D (CPU1), C2000Ware driverlib
// Change the gains here after retuning the 5 mH model (1_simulink/README).
//#############################################################################
#ifndef CONTROL_H
#define CONTROL_H

//---------------------------------------------------------------- PWM / timing
#define PWM_FREQ_HZ      20000UL
#define EPWMCLK_HZ       100000000UL   // F2837xD: 200 MHz / 2. If the scope shows 10 kHz, the _LAUNCHXL_F28379D symbol is missing
#define TBPRD            ((uint16_t)(EPWMCLK_HZ / (2UL * PWM_FREQ_HZ)))   // 2500, up-down
#define DOUBLE_UPDATE    1             // 1: sample + update at counter zero AND period
                                       //    (Ts = 25 us, delay 25 us)  <- recommended
                                       // 0: only at zero (Ts = 50 us, delay 50 us)
#if DOUBLE_UPDATE
#define TS_CTRL          25.0e-6f
#else
#define TS_CTRL          50.0e-6f
#endif

//---------------------------------------------------------------- references, limits
#define VREF_FINAL       400.0f        // [V]
#define VREF_SLEW        8000.0f       // [V/s] soft-start ramp
#define IREF_MAX         4.0f          // [A] per phase (outer PI clamp)
#define D_MIN            0.10f
#define D_MAX            0.80f

//---------------------------------------------------------------- protections
#define VOUT_OVP         450.0f        // [V]  trip
#define IL_OCP           6.0f          // [A]  trip, per phase
#define VIN_MIN_RUN      100.0f        // [V]  PWM is not started below this input

//---------------------------------------------------------------- PI gains (parallel form, forward Euler)
// GAIN_SET 0: robust RCO seed 1 of the 12.375 mH design (Paper 2) - too fast for 5 mH
// GAIN_SET 1: bring-up gains for 5 mH - current-loop gains scaled by L (5/12.375),
//             same current-loop crossover (about 2.2 kHz, PM about 50 deg incl. delay).
//             Use these for the first HIL runs until the RCO retune for 5 mH is done.
// GAIN_SET 1: bring-up (current loop scaled from 12.375 mH)
// GAIN_SET 2: RCO robust, proposed = representative run (study seed 1)
// GAIN_SET 3: RCO nominal (ablation: tuned on the nominal plant only)
// GAIN_SET 4: RCO robust without delay (ablation)
// GAIN_SET 5: conventional (Paper-1 gains, inner scaled to 5 mH)
// GAIN_SET 6: classical delay-aware loop shaping (classical_design.m)
#define GAIN_SET         1
#if GAIN_SET == 2
#define KPV 0.0732f
#define KIV 191.65f
#define KPI_ 0.2230f
#define KII_ 775.9f
#elif GAIN_SET == 3
#define KPV 0.1509f
#define KIV 281.46f
#define KPI_ 0.2721f
#define KII_ 484.5f
#elif GAIN_SET == 4
#define KPV 0.1414f
#define KIV 178.54f
#define KPI_ 0.2858f
#define KII_ 20.0f
#elif GAIN_SET == 5
#define KPV 0.1f
#define KIV 500.0f
#define KPI_ 0.323f
#define KII_ 202.0f
#elif GAIN_SET == 6
#define KPV 0.0963f
#define KIV 37.52f
#define KPI_ 0.1345f
#define KII_ 262.0f
#else
#define KPV 0.0977f
#define KIV 50.0f
#define KPI_ 0.176f
#define KII_ 389.0f
#endif
#define KPI1 KPI_
#define KII1 KII_
#define KPI2 KPI_
#define KII2 KII_


//---------------------------------------------------------------- sensor scaling (see schematic sheet 4)
#define ADC_VREF         3.0f          // LAUNCHXL-F28379D: REF5030 -> 3.0 V. Keep every ADC pin below 3.0 V
#define ADC_COUNTS       4096.0f
// Voltages: V_adc = V * 16k/4.016M * 1.5 = 0.0059761 * V
#define K_VOLT           (ADC_VREF / ADC_COUNTS / 0.0059761f)      // [V per count]
// Currents: V_adc = (2/3) * (0.5 + 0.4 * I)  ->  I = (1.5 * V_adc - V0) / 0.4
#define CS_SENS          0.4f          // [V/A] ACS724LLCTR-10AU at 5 V
#define CS_DIV           1.5f          // inverse of the 2/3 divider
#define CS_ZERO_NOM      0.5f          // [V] nominal zero-current output (calibrated at start)
#define CS_ZERO_MIN      0.45f         // [V] accepted range of the calibrated zero
#define CS_ZERO_MAX      0.55f         //     (+-0.125 A); 0.59 = calibrated with current flowing
#define IL_IDLE_MIN      (-0.5f)       // [A] plausible phase current before start
#define IL_IDLE_MAX      1.5f          //     (idle current through the diodes is about 0.3-0.6 A)

//---------------------------------------------------------------- ADC channels (schematic sheet 5)
//  LAUNCHXL-F28379D:
//  Vout -> ADCINA3 (J3.26)   IL1 -> ADCINB2 (J3.28)
//  IL2  -> ADCINC2 (J3.27)   Vin -> ADCINA4 (J7.69)
#define ADC_ACQ_CYCLES   100U          // 100 SYSCLK = 500 ns at 200 MHz: divider source ~0.73 kOhm, no external cap

#endif
