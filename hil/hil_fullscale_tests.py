"""
hil_fullscale_tests.py  -  automated C-HIL tests, full-scale 1 kW IBC
=====================================================================
Runs the journal tests on the Typhoon HIL with the LaunchPad in the loop and
saves every capture as CSV (time, Vout, Vin, IL1, IL2).

Run it from Typhoon HIL Control Center (Script editor / TyphoonTest IDE) or
with the Python that ships with Typhoon HIL Control Center, AFTER:
  1. the model ibc_fullscale.tse is compiled (Schematic Editor > Compile),
  2. the LaunchPad runs the full-scale firmware (CCS, Debug > Resume),
  3. the wiring of the guide is done (PWM -> DI1/DI2, AO1/AO5/AO3/AO4 -> ADC via the 2.7k/1k dividers).
  4. the LaunchPad program was restarted WITH THE SIMULATION STOPPED (g_cal_ok = 1).

Names below must match the component names in your Typhoon model.
Written against the Typhoon HIL API 1.32 function list; not yet run on a device.
"""
import os
import time
import typhoon.api.hil as hil

# ----------------------------------------------------------------- settings
MODEL_CPD = r"C:\path\to\HIL\ibc_fullscale_DI Target files\ibc_fullscale_DI.cpd"   # <- your path
USE_VIRTUAL_HIL = False          # True only for a quick open-loop check without hardware
OUT_DIR = r"C:\HIL\results"      # CSV files are written here

SRC_VIN = "Vin_src"              # DC voltage source (the measurement is named "Vin")
LOAD_CONTACTOR = "K_load"        # contactor in series with the second 320 ohm
SIGNALS = ["Vout", "Vin", "IL1", "IL2"]   # measurement component names

# Analog outputs = same voltages as the real sensor chain (see the guide, section 4).
# Typhoon scaling = signal value that gives the analog-output full scale.
K_V = 0.0059761                  # V at ADC per volt  (400 V -> 2.39 V)
K_I = 0.26667                    # V at ADC per amp
I_OFFSET = 0.33333               # V at ADC at 0 A
# Each AO reaches the ADC through a 2.7 kOhm / 1 kOhm divider (ratio 1/3.7),
# so even AO = +10 V gives only 2.70 V at the 3.0-V ADC. The AO therefore
# outputs 3.7x the ADC voltage.
DIV = 1.0 / 3.7
# Typhoon scaling = signal units per 1 V at the analog output ("V per 1 Vdac"),
# offset in volts at the output:  AO = signal / scaling + offset.
# Channels as wired on the bench (Dec 2026): AO1 Vout, AO5 IL1, AO3 IL2, AO4 Vin.
AO = {  # channel: (signal, scaling, offset in volts at the AO terminal)
    1: ("Vout", DIV / K_V, 0.0),           # 45.22 V per V
    5: ("IL1",  DIV / K_I, I_OFFSET / DIV),   # 1.013 A per V, 1.233 V
    3: ("IL2",  DIV / K_I, I_OFFSET / DIV),
    4: ("Vin",  DIV / K_V, 0.0),
}

CAPTURE_SAMPLES = 100_000        # 100 000 samples x 1 us = 100 ms window
DECIMATION = 5                   # 200 ns model step x 5 = 1 us per sample (use 1 if the step is 1 us)


# ----------------------------------------------------------------- helpers
def capture(tag, action=None, pre_s=0.02):
    """Start a forced capture, perform `action` shortly after, save CSV."""
    os.makedirs(OUT_DIR, exist_ok=True)
    fname = os.path.join(OUT_DIR, f"{tag}.csv")
    ok = hil.start_capture([DECIMATION, len(SIGNALS), CAPTURE_SAMPLES, False],
                           ["Forced"], [SIGNALS, []], fileName=fname)
    if not ok:
        print(f"  capture '{tag}' did not start")
        return
    time.sleep(pre_s)
    if action:
        action()
    while hil.capture_in_progress():
        time.sleep(0.05)
    print(f"  saved {fname}")


def wait_user(msg):
    input(f"\n>>> {msg}\n    Press Enter to continue...")


# ----------------------------------------------------------------- run
print("Loading model ...")
if not hil.load_model(file=MODEL_CPD, vhil_device=USE_VIRTUAL_HIL):
    raise SystemExit("Model did not load - check MODEL_CPD and that it is compiled.")

for ch, (sig, sc, off) in AO.items():
    hil.set_analog_output(ch, sig, scaling=sc, offset=off)
    print(f"AO{ch}: {sig:5s} scaling={sc:8.3f} per V  offset={off:.3f} V")

hil.set_source_constant_value(SRC_VIN, value=180.0)
hil.set_contactor(LOAD_CONTACTOR, swControl=True, swState=True)    # full load
hil.start_simulation()

wait_user("LaunchPad NOT yet connected. Measure with a multimeter (PWM off, Vin 180 V):\n"
          "    at the AO terminals:   AO1 ~ 3.96 V, AO4 ~ 3.98 V, AO2/AO3 ~ 1.23 V\n"
          "    at the divider outputs: AO1 ~ 1.07 V, AO4 ~ 1.08 V, AO2/AO3 ~ 0.33 V\n"
          "    nothing negative, nothing above 3.0 V at a divider output.\n"
          "Then connect the LaunchPad, check g_vin ~ 180 and g_vout ~ 179 in CCS,\n"
          "set g_cmd = 1 and wait until g_vout reads about 400.")

gain_set = input("Name of the gain set now in control.h (proposed / conv / nominal / nodelay): ").strip() or "gains"

print("\n1) Steady state at 180 V")
capture(f"{gain_set}_steady_180V")

print("2) Input step 180 -> 250 V")
capture(f"{gain_set}_input_step", lambda: hil.set_source_constant_value(SRC_VIN, value=250.0))
time.sleep(1.0)

print("3) Steady state at 250 V")
capture(f"{gain_set}_steady_250V")

print("4) Load step 50 -> 100 % at 250 V")
hil.set_contactor(LOAD_CONTACTOR, swControl=True, swState=False)   # 50 % load
time.sleep(1.0)
capture(f"{gain_set}_load_step",
        lambda: hil.set_contactor(LOAD_CONTACTOR, swControl=True, swState=True))
time.sleep(1.0)

print("5) Back to 180 V")
hil.set_source_constant_value(SRC_VIN, value=180.0, ramp_time=0.5)
time.sleep(1.0)

wait_user("In CCS set g_cmd = 0 (PWM off).")
hil.stop_simulation()
print("Done. Send the CSV files for plotting.")
