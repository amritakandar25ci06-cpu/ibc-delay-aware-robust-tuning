"""
ol_capture.py - open-loop captures of the full-scale IBC model on Virtual HIL
Saves two CSV files (time, Vout, IL1, IL2) for the journal figure.

Run from Typhoon HIL Control Center: Tools > Script editor (or TyphoonTest IDE),
open this file and press Run. Close HIL SCADA first (it reloads the model).
"""
import os
import time
import typhoon.api.hil as hil

MODEL_CPD = r"C:\path\to\HIL\ibc_fullscale Target files\ibc_fullscale.cpd"
OUT_DIR = r"C:\path\to\HIL\results"
SIGNALS = ["Vout", "IL1", "IL2"]
N_SAMPLES = 20000      # at the model time step (about 1 us) -> about 20 ms
DECIMATION = 1


def capture(fname):
    os.makedirs(OUT_DIR, exist_ok=True)
    path = os.path.join(OUT_DIR, fname)
    ok = hil.start_capture([DECIMATION, len(SIGNALS), N_SAMPLES, False],
                           ["Forced"], [SIGNALS, []], fileName=path)
    if not ok:
        print("capture did not start:", fname)
        return
    while hil.capture_in_progress():
        time.sleep(0.2)
    print("saved", path)


if not hil.load_model(file=MODEL_CPD, vhil_device=True):
    raise SystemExit("Model did not load - check MODEL_CPD")

hil.set_scada_input_value("enable", 1)
hil.set_scada_input_value("duty", 0.55)
hil.set_source_constant_value("Vin_src", value=180.0)
hil.set_contactor("K_load", swControl=True, swState=True)
hil.start_simulation()
time.sleep(10)                      # let it reach steady state
capture("ol_180V_full.csv")

hil.set_scada_input_value("duty", 0.375)      # duty first, then input voltage
time.sleep(2)
hil.set_source_constant_value("Vin_src", value=250.0)
time.sleep(10)
capture("ol_250V_full.csv")

hil.stop_simulation()
print("Done - send the two CSV files.")
