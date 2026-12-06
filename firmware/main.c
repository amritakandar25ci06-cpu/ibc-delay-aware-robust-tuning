//#############################################################################
// main.c - cascaded PI control of a two-phase interleaved boost converter
//          (180-250 V -> 400 V, 1 kW, 20 kHz, 180 deg interleaving)
// Target : LAUNCHXL-F28379D (CPU1 only), C2000Ware driverlib (copy into the
//          f2837xd "empty_driverlib_project" and build in CCS).
//          Add the predefined symbol _LAUNCHXL_F28379D (10 MHz crystal).
//
// Signal flow (identical to the Simulink model ibc_hw_full):
//   ePWM1 counter = 0 (and = TBPRD if DOUBLE_UPDATE) -> ADC SOC (Vout, IL1, IL2, Vin)
//   -> ADCA1 ISR: scale, protect, Vref soft start, outer PI -> iref (per phase),
//      two inner PIs -> d1, d2 -> CMPA (shadow, loaded at the next zero/period)
//   ePWM1A = phase 1, ePWM2A = phase 2 (synchronised, 180 deg shifted)
//
// Run from CCS: build, load, run. In the Expressions window:
//   g_cmd = 1  -> start (PWM on, soft start to 400 V)
//   g_cmd = 0  -> stop (PWM off)
//   g_state, g_fault, g_vout, g_il1, g_il2, g_vin, g_d1, g_d2 to watch
//   g_log[]    -> 3 x 512 samples for the CCS graph (Vout, IL1, IL2)
//#############################################################################
#include "driverlib.h"
#include "device.h"
#include "control.h"
#include <math.h>

//---------------------------------------------------------------- types
typedef struct { float kp, kits, integ, lo, hi; } PI_t;
typedef enum { ST_IDLE = 0, ST_RUN = 1, ST_FAULT = 2 } state_t;

#define FAULT_OVP   0x1U
#define FAULT_OCP1  0x2U
#define FAULT_OCP2  0x4U
#define FAULT_ADC   0x8U

//---------------------------------------------------------------- globals (watch in CCS)
volatile uint16_t g_cmd = 0;          // write 1 to start, 0 to stop
volatile state_t  g_state = ST_IDLE;
volatile uint16_t g_fault = 0;
volatile float g_vout, g_vin, g_il1, g_il2, g_vref, g_iref, g_d1, g_d2;
volatile float g_cs_zero1 = CS_ZERO_NOM, g_cs_zero2 = CS_ZERO_NOM;

// ---- start interlock and re-calibration (added Dec 2026)
// g_cal_ok = 1 when both current-sensor zeros were measured inside
//            CS_ZERO_MIN..CS_ZERO_MAX (i.e. with no inductor current).
// g_recal  : write 1 while idle WITH THE PLANT STOPPED (HIL simulation
//            stopped / power off) to measure the zeros again; it returns
//            to 0 when done, and g_cal_ok shows whether it succeeded.
// g_block  : why g_cmd = 1 was refused (0 = started). Bits add up:
//            1 zeros not calibrated, 2 IL1 implausible, 4 IL2 implausible,
//            8 Vin below VIN_MIN_RUN.
volatile uint16_t g_cal_ok = 0, g_recal = 0, g_block = 0;
static float recalSum1 = 0.0f, recalSum2 = 0.0f;
static uint16_t recalN = 0;

#define LOG_N 256U      // 3 x 256 floats fits one RAM block (512 did not link)
#define LOG_DEC 4U                    // one log point every 4 ISR calls
#pragma DATA_SECTION(g_log, "ramgs0")   // large log array -> GS RAM (did not fit in RAMLS5)
float g_log[3][LOG_N];
static uint16_t logIdx = 0, logDec = 0;

static PI_t piV, piI1, piI2;

//---------------------------------------------------------------- loop-gain measurement (sine injection)
// Set in CCS while running (g_state = ST_RUN):
//   g_inj_loop = 1 -> inner loop of phase 1 (break at d1), 0 -> outer loop (break at iref)
//   g_inj_f    = frequency [Hz], g_inj_amp = amplitude (duty for loop 1, A for loop 0)
//   g_inj_on   = 1 -> starts; after settling + measuring, g_inj_done = 1 and
//   g_L_dB / g_L_deg hold the loop gain L(j2 pi f) = -C/D, measured with an
//   on-line DFT over g_inj_cycles whole periods (DC and harmonics rejected).
//   Then set the next frequency and g_inj_on = 1 again.
volatile uint16_t g_inj_on = 0, g_inj_done = 0, g_inj_loop = 1;
volatile float g_inj_f = 500.0f, g_inj_amp = 0.01f;
volatile uint16_t g_inj_cycles = 50, g_inj_settle = 20;
volatile float g_L_dB = 0.0f, g_L_deg = 0.0f;
static float injTh = 0.0f, cC = 0, cS = 0, dC = 0, dS = 0;
static uint16_t injCyc = 0, injPrev = 0;

// execution-time pin: GPIO4 (LaunchPad J4 pin 36) is high while the ISR runs
#define TIMING_GPIO 4U

//---------------------------------------------------------------- prototypes
static void initGPIO(void);
static void initEPWM(uint32_t base, bool isSlave);
static void initADC(void);
static void pwmOff(void);
static void pwmOn(void);
static void calibrateCurrentOffsets(void);
static uint16_t zeroOk(float z) { return (z > CS_ZERO_MIN && z < CS_ZERO_MAX) ? 1U : 0U; }
__interrupt void controlISR(void);

//---------------------------------------------------------------- PI (forward Euler, clamping anti-windup)
static inline float sat(float x, float lo, float hi)
{
    return (x > hi) ? hi : ((x < lo) ? lo : x);
}

static inline float PI_run(PI_t *c, float e)
{
    float u  = c->kp * e + c->integ;          // y[k] = Kp e[k] + x[k]
    float us = sat(u, c->lo, c->hi);
    // integrate unless the output is saturated AND e pushes further into saturation
    if (!((u > c->hi && e > 0.0f) || (u < c->lo && e < 0.0f)))
        c->integ += c->kits * e;              // x[k+1] = x[k] + Ki Ts e[k]
    return us;
}

static void PI_init(PI_t *c, float kp, float ki, float lo, float hi, float x0)
{
    c->kp = kp; c->kits = ki * TS_CTRL; c->lo = lo; c->hi = hi; c->integ = x0;
}

//---------------------------------------------------------------- main
void main(void)
{
    Device_init();
    Device_initGPIO();
    Interrupt_initModule();
    Interrupt_initVectorTable();

    // F2837xD: SYSCLK = 200 MHz, EPWMCLK = SYSCLK / 2 = 100 MHz (reset default)
    SysCtl_setEPWMClockDivider(SYSCTL_EPWMCLK_DIV_2);
    SysCtl_disablePeripheral(SYSCTL_PERIPH_CLK_TBCLKSYNC);

    initGPIO();
    initEPWM(EPWM1_BASE, false);
    initEPWM(EPWM2_BASE, true);
    pwmOff();                                            // gates low until g_cmd = 1
    initADC();

    Interrupt_register(INT_ADCA1, &controlISR);
    Interrupt_enable(INT_ADCA1);

    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_TBCLKSYNC); // start both counters together

    calibrateCurrentOffsets();                          // power stage must be OFF here

    EINT;
    ERTM;

    for (;;)
    {
        // slow background loop: start / stop / fault reset
        if (g_cmd == 1U && g_state == ST_IDLE)
        {
            uint16_t b = 0U;
            if (g_cal_ok == 0U)                                   b |= 1U;
            if (g_il1 < IL_IDLE_MIN || g_il1 > IL_IDLE_MAX)      b |= 2U;
            if (g_il2 < IL_IDLE_MIN || g_il2 > IL_IDLE_MAX)      b |= 4U;
            if (g_vin <= VIN_MIN_RUN)                             b |= 8U;
            g_block = b;
        }
        if (g_cmd == 1U && g_state == ST_IDLE && g_block == 0U)
        {
            PI_init(&piV,  KPV,  KIV,  0.0f,  IREF_MAX, 0.0f);
            PI_init(&piI1, KPI1, KII1, D_MIN, D_MAX,    D_MIN);
            PI_init(&piI2, KPI2, KII2, D_MIN, D_MAX,    D_MIN);
            g_vref  = g_vout;                            // ramp starts at the present Vout
            g_state = ST_RUN;
            pwmOn();
        }
        else if (g_cmd == 0U && g_state != ST_IDLE)
        {
            pwmOff();
            g_state = ST_IDLE;
            g_fault = 0;
        }
        if (g_cmd == 0U) g_block = 0U;
    }
}

//---------------------------------------------------------------- control ISR
__interrupt void controlISR(void)
{
    GPIO_writePin(TIMING_GPIO, 1);
    // ---- read and scale (12-bit, 3.3 V internal reference)
    float vout = (float)ADC_readResult(ADCARESULT_BASE, ADC_SOC_NUMBER0) * K_VOLT;
    float vin  = (float)ADC_readResult(ADCARESULT_BASE, ADC_SOC_NUMBER1) * K_VOLT;
    float va1  = (float)ADC_readResult(ADCBRESULT_BASE, ADC_SOC_NUMBER0) * (ADC_VREF / ADC_COUNTS);
    float va2  = (float)ADC_readResult(ADCCRESULT_BASE, ADC_SOC_NUMBER0) * (ADC_VREF / ADC_COUNTS);
    float il1  = (CS_DIV * va1 - g_cs_zero1) / CS_SENS;
    float il2  = (CS_DIV * va2 - g_cs_zero2) / CS_SENS;
    g_vout = vout; g_vin = vin; g_il1 = il1; g_il2 = il2;

    // ---- on-request re-calibration of the current-sensor zeros (idle only)
    if (g_state == ST_IDLE && g_recal == 1U)
    {
        recalSum1 += CS_DIV * va1;
        recalSum2 += CS_DIV * va2;
        if (++recalN >= 1024U)
        {
            float z1 = recalSum1 / 1024.0f, z2 = recalSum2 / 1024.0f;
            g_cal_ok = (zeroOk(z1) && zeroOk(z2)) ? 1U : 0U;
            if (g_cal_ok) { g_cs_zero1 = z1; g_cs_zero2 = z2; }
            recalSum1 = 0.0f; recalSum2 = 0.0f; recalN = 0U;
            g_recal = 0U;
        }
    }

    // ---- protections (act in the same sample)
    if (g_state == ST_RUN)
    {
        uint16_t f = 0;
        if (vout > VOUT_OVP) f |= FAULT_OVP;
        if (il1  > IL_OCP)   f |= FAULT_OCP1;
        if (il2  > IL_OCP)   f |= FAULT_OCP2;
        if (f) { pwmOff(); g_fault = f; g_state = ST_FAULT; }
    }

    // ---- cascaded PI
    if (g_state == ST_RUN)
    {
        g_vref += VREF_SLEW * TS_CTRL;                   // soft start
        if (g_vref > VREF_FINAL) g_vref = VREF_FINAL;

        // ---- optional sine injection for the loop-gain measurement
        float x = 0.0f, sn = 0.0f, cs = 1.0f;
        if (g_inj_on && !injPrev)                       // new measurement started
        {
            g_inj_done = 0; injCyc = 0; injTh = 0.0f; cC = cS = dC = dS = 0.0f;
        }
        injPrev = g_inj_on;
        if (g_inj_on)
        {
            injTh += 6.2831853f * g_inj_f * TS_CTRL;
            if (injTh >= 6.2831853f)
            {
                injTh -= 6.2831853f;
                injCyc++;
                if (injCyc == g_inj_settle) { cC = cS = dC = dS = 0.0f; }
                if (injCyc >= (uint16_t)(g_inj_settle + g_inj_cycles))
                {
                    // L = -C/D  with C, D the DFT coefficients of the controller
                    // output (before injection) and of the total signal (after)
                    float re = -(cC*dC + cS*dS), im = (cS*dC - cC*dS);
                    float den = dC*dC + dS*dS;
                    g_L_dB  = 10.0f * log10f((re*re + im*im) / (den*den) + 1e-30f);
                    g_L_deg = atan2f(im, re) * 57.29578f;
                    g_inj_on = 0; g_inj_done = 1; injCyc = 0; injTh = 0.0f;
                }
            }
            sn = sinf(injTh); cs = cosf(injTh);
            x  = g_inj_amp * sn;
        }

        float r    = PI_run(&piV, g_vref - vout);        // outer-controller output
        float iref = r;
        if (g_inj_on && g_inj_loop == 0U) iref = r + x;  // break point: iref
        float c1   = PI_run(&piI1, iref - il1);
        float d1   = c1;
        if (g_inj_on && g_inj_loop == 1U) d1 = sat(c1 + x, D_MIN, D_MAX);   // break point: d1
        float d2   = PI_run(&piI2, iref - il2);

        if (g_inj_on && injCyc >= g_inj_settle)         // accumulate the DFT
        {
            float cv = (g_inj_loop == 1U) ? c1 : r;
            float dv = (g_inj_loop == 1U) ? d1 : iref;
            cC += cv * cs; cS += cv * sn; dC += dv * cs; dS += dv * sn;
        }

        EPWM_setCounterCompareValue(EPWM1_BASE, EPWM_COUNTER_COMPARE_A, (uint16_t)(d1 * (float)TBPRD));
        EPWM_setCounterCompareValue(EPWM2_BASE, EPWM_COUNTER_COMPARE_A, (uint16_t)(d2 * (float)TBPRD));
        g_iref = iref; g_d1 = d1; g_d2 = d2;
    }

    // ---- log for the CCS graph
    if (++logDec >= LOG_DEC)
    {
        logDec = 0;
        g_log[0][logIdx] = vout; g_log[1][logIdx] = il1; g_log[2][logIdx] = il2;
        if (++logIdx >= LOG_N) logIdx = 0;
    }

    // ---- housekeeping
    if (ADC_getInterruptOverflowStatus(ADCA_BASE, ADC_INT_NUMBER1))
    {
        ADC_clearInterruptOverflowStatus(ADCA_BASE, ADC_INT_NUMBER1);
        // ISR too slow. Halting the CPU in the debugger also sets this flag,
        // so it is reported only while the converter runs.
        if (g_state == ST_RUN) g_fault |= FAULT_ADC;
    }
    ADC_clearInterruptStatus(ADCA_BASE, ADC_INT_NUMBER1);
    Interrupt_clearACKGroup(INTERRUPT_ACK_GROUP1);
    GPIO_writePin(TIMING_GPIO, 0);
}

//---------------------------------------------------------------- GPIO: ePWM1A = GPIO0, ePWM2A = GPIO2
static void initGPIO(void)
{
    GPIO_setPadConfig(TIMING_GPIO, GPIO_PIN_TYPE_STD);           // ISR timing pin
    GPIO_setPinConfig(GPIO_4_GPIO4);
    GPIO_setDirectionMode(TIMING_GPIO, GPIO_DIR_MODE_OUT);
    GPIO_writePin(TIMING_GPIO, 0);

    GPIO_setPadConfig(0, GPIO_PIN_TYPE_STD);
#ifdef GPIO_0_EPWM1A
    GPIO_setPinConfig(GPIO_0_EPWM1A);           // F2837xD naming
#else
    GPIO_setPinConfig(GPIO_0_EPWM1_A);
#endif
    GPIO_setPadConfig(2, GPIO_PIN_TYPE_STD);
#ifdef GPIO_2_EPWM2A
    GPIO_setPinConfig(GPIO_2_EPWM2A);
#else
    GPIO_setPinConfig(GPIO_2_EPWM2_A);
#endif
}

//---------------------------------------------------------------- ePWM
// Up-down counter, TBPRD = 2500 (20 kHz). Output A is HIGH while counter < CMPA,
// so the on-time is centred on counter = 0 and duty = CMPA / TBPRD.
// ePWM2 is loaded with phase = TBPRD (counting down) at each ePWM1 zero -> 180 deg.
static void initEPWM(uint32_t base, bool isSlave)
{
    EPWM_setClockPrescaler(base, EPWM_CLOCK_DIVIDER_1, EPWM_HSCLOCK_DIVIDER_1);
    EPWM_setTimeBasePeriod(base, TBPRD);
    EPWM_setPeriodLoadMode(base, EPWM_PERIOD_SHADOW_LOAD);
    EPWM_setTimeBaseCounter(base, isSlave ? TBPRD : 0U);
    EPWM_setTimeBaseCounterMode(base, EPWM_COUNTER_MODE_UP_DOWN);

    EPWM_setCounterCompareShadowLoadMode(base, EPWM_COUNTER_COMPARE_A,
#if DOUBLE_UPDATE
        EPWM_COMP_LOAD_ON_CNTR_ZERO_PERIOD);
#else
        EPWM_COMP_LOAD_ON_CNTR_ZERO);
#endif
    EPWM_setCounterCompareValue(base, EPWM_COUNTER_COMPARE_A, (uint16_t)(D_MIN * (float)TBPRD));

    EPWM_setActionQualifierAction(base, EPWM_AQ_OUTPUT_A, EPWM_AQ_OUTPUT_LOW,
                                  EPWM_AQ_OUTPUT_ON_TIMEBASE_UP_CMPA);
    EPWM_setActionQualifierAction(base, EPWM_AQ_OUTPUT_A, EPWM_AQ_OUTPUT_HIGH,
                                  EPWM_AQ_OUTPUT_ON_TIMEBASE_DOWN_CMPA);

    // one-shot trip forces output A low (used for stop and for faults)
    EPWM_setTripZoneAction(base, EPWM_TZ_ACTION_EVENT_TZA, EPWM_TZ_ACTION_LOW);

    if (isSlave)
    {
        EPWM_enablePhaseShiftLoad(base);
        EPWM_setPhaseShift(base, TBPRD);
        EPWM_setCountModeAfterSync(base, EPWM_COUNT_MODE_DOWN_AFTER_SYNC);
    }
    else
    {
        EPWM_disablePhaseShiftLoad(base);
        EPWM_setSyncOutPulseMode(base, EPWM_SYNC_OUT_PULSE_ON_COUNTER_ZERO);
        // ADC start of conversion from ePWM1
        EPWM_setADCTriggerSource(base, EPWM_SOC_A,
#if DOUBLE_UPDATE
            EPWM_SOC_TBCTR_ZERO_OR_PERIOD);
#else
            EPWM_SOC_TBCTR_ZERO);
#endif
        EPWM_setADCTriggerEventPrescale(base, EPWM_SOC_A, 1U);
        EPWM_enableADCTrigger(base, EPWM_SOC_A);
    }
}

static void pwmOff(void)
{
    EPWM_forceTripZoneEvent(EPWM1_BASE, EPWM_TZ_FORCE_EVENT_OST);
    EPWM_forceTripZoneEvent(EPWM2_BASE, EPWM_TZ_FORCE_EVENT_OST);
}

static void pwmOn(void)
{
    EPWM_setCounterCompareValue(EPWM1_BASE, EPWM_COUNTER_COMPARE_A, (uint16_t)(D_MIN * (float)TBPRD));
    EPWM_setCounterCompareValue(EPWM2_BASE, EPWM_COUNTER_COMPARE_A, (uint16_t)(D_MIN * (float)TBPRD));
    EPWM_clearTripZoneFlag(EPWM1_BASE, EPWM_TZ_INTERRUPT | EPWM_TZ_FLAG_OST);
    EPWM_clearTripZoneFlag(EPWM2_BASE, EPWM_TZ_INTERRUPT | EPWM_TZ_FLAG_OST);
}

//---------------------------------------------------------------- ADC
// ADCA: SOC0 Vout (A3, J3.26), SOC1 Vin (A4, J7.69)
// ADCB: SOC0 IL1 (B2, J3.28)            ADCC: SOC0 IL2 (C2, J3.27)
// ADCINA2 is avoided (shorted to VREFHI on early LaunchPad revisions).
// All three ADCs convert IL1, IL2 and Vout at the same instant.
static void initADC(void)
{
    const uint32_t adc[3] = { ADCA_BASE, ADCB_BASE, ADCC_BASE };
    uint16_t k;
    for (k = 0; k < 3U; k++)
    {
        // F2837xD: external 3.0 V reference (REF5030 on the LaunchPad), 12-bit
        ADC_setMode(adc[k], ADC_RESOLUTION_12BIT, ADC_MODE_SINGLE_ENDED);
        ADC_setPrescaler(adc[k], ADC_CLK_DIV_4_0);          // 200 / 4 = 50 MHz ADCCLK
        ADC_setInterruptPulseMode(adc[k], ADC_PULSE_END_OF_CONV);
        ADC_enableConverter(adc[k]);
    }
    DEVICE_DELAY_US(1000);

    ADC_setupSOC(ADCA_BASE, ADC_SOC_NUMBER0, ADC_TRIGGER_EPWM1_SOCA, ADC_CH_ADCIN3, ADC_ACQ_CYCLES);
    ADC_setupSOC(ADCA_BASE, ADC_SOC_NUMBER1, ADC_TRIGGER_EPWM1_SOCA, ADC_CH_ADCIN4, ADC_ACQ_CYCLES);
    ADC_setupSOC(ADCB_BASE, ADC_SOC_NUMBER0, ADC_TRIGGER_EPWM1_SOCA, ADC_CH_ADCIN2, ADC_ACQ_CYCLES);
    ADC_setupSOC(ADCC_BASE, ADC_SOC_NUMBER0, ADC_TRIGGER_EPWM1_SOCA, ADC_CH_ADCIN2, ADC_ACQ_CYCLES);

    // interrupt after the last ADCA conversion (SOC1); B and C finish earlier
    ADC_setInterruptSource(ADCA_BASE, ADC_INT_NUMBER1, ADC_SOC_NUMBER1);
    ADC_enableInterrupt(ADCA_BASE, ADC_INT_NUMBER1);
    ADC_clearInterruptStatus(ADCA_BASE, ADC_INT_NUMBER1);
}

//---------------------------------------------------------------- zero-current calibration
// Called with interrupts disabled and the power stage OFF (no inductor current).
// Waits for 1024 ADC conversions (the ePWM keeps triggering) and averages them.
static void calibrateCurrentOffsets(void)
{
    float s1 = 0.0f, s2 = 0.0f;
    uint16_t n;
    for (n = 0; n < 1024U; n++)
    {
        while (!ADC_getInterruptStatus(ADCA_BASE, ADC_INT_NUMBER1)) { }
        ADC_clearInterruptStatus(ADCA_BASE, ADC_INT_NUMBER1);
        s1 += (float)ADC_readResult(ADCBRESULT_BASE, ADC_SOC_NUMBER0);
        s2 += (float)ADC_readResult(ADCCRESULT_BASE, ADC_SOC_NUMBER0);
    }
    {
        float z1 = CS_DIV * (s1 / 1024.0f) * (ADC_VREF / ADC_COUNTS);
        float z2 = CS_DIV * (s2 / 1024.0f) * (ADC_VREF / ADC_COUNTS);
        // nominal 0.5 V; outside CS_ZERO_MIN..MAX means current was flowing
        // (plant running during calibration) or a wiring problem: keep the
        // nominal values and refuse to start until g_recal succeeds.
        g_cal_ok = (zeroOk(z1) && zeroOk(z2)) ? 1U : 0U;
        if (g_cal_ok) { g_cs_zero1 = z1; g_cs_zero2 = z2; }
    }
    Interrupt_clearACKGroup(INTERRUPT_ACK_GROUP1);
}
