# Delay-aware robust tuning of digital cascaded PI control for a two-phase interleaved boost converter

Code and data for the journal article *Delay-Aware, Robustness-Aware Tuning of Digital Cascaded PI Control for a 1-kW Two-Phase Interleaved Boost Converter With Controller Hardware-in-the-Loop Validation* (A. Kandar, B. Bhushan, A. Matta, Delhi Technological University).

Converter: 180–250 V → 400 V, 1 kW, two interleaved phases of 5 mH, 47 µF output, 20 kHz, 25-µs control period with double-update PWM (one-period computational delay).

## Contents

| Folder | What it holds |
|---|---|
| `matlab/` | Simulink model builder, discrete small-signal model, robust fitness, RCO/PSO/DE, the 10-seed study, ablations, Monte Carlo, tuning-choice variants, stability maps, figures |
| `firmware/` | `main.c`, `control.h` for the LAUNCHXL-F28379D (TI C2000Ware driverlib, CCS). `GAIN_SET` 1–5 selects the gain sets of the article |
| `hil/` | Typhoon HIL scripts: open-loop capture, closed-loop test sequence, analysis of the captures (`hil_analysis.py`) |
| `data/simulation/` | Results behind every simulation table and figure (CSV) |
| `data/hil/` | Virtual-HIL open-loop captures; closed-loop C-HIL captures are added after the HIL tests |

## Reproducing the simulation results (MATLAB R2024a, Simulink, Specialized Power Systems, Control System and Statistics toolboxes)

```matlab
cd matlab
setup_ibc_5mH           % builds ibc_5mH.slx and checks polarities (prints PASS)
overnight               % 10 seeds x RCO/PSO/DE, then the two ablations   (long: run serially)
final_runs              % gains, margins.csv, table_nominal.csv, figures, mc_results.csv
overnight2              % tuning-choice variants, variants.csv, stability-map grids
replot_stability_map(180); replot_stability_map(250)
```

Settings are in `config_ibc.m`. With 16 GB RAM, keep `cfg.useParallel = false`; the scripts switch off Simulation Data Inspector archiving, which otherwise fills memory. All `study_*.mat` files must stay directly in `results/`.

## Firmware

Import into Code Composer Studio as a C2000Ware driverlib project for the F28379D (CPU1, RAM configuration), define `_LAUNCHXL_F28379D`. Watch `g_state`, `g_fault`, `g_block`, `g_vout`, `g_vin`, `g_il1`, `g_il2`, `g_cs_zero1/2`; write `g_cmd = 1` to start. The current-sensor zeros are calibrated at reset **with the plant stopped**; `g_recal = 1` repeats the calibration. `g_block` shows why a start was refused. Loop gains are measured on the controller with `g_inj_*` (sine injection, DFT over whole periods).

## C-HIL interface

Each HIL analog output reaches its ADC pin through a 2.7 kΩ / 1 kΩ divider with a Schottky clamp; the analog outputs are scaled by 3.7 (Vout, Vin: 45.22 V per V; IL1, IL2: 1.013 A per V, offset 1.233 V) and limited to 0–10 V. PWM1/PWM2 (J4 pins 40/38) drive the HIL digital inputs 1/2.

## Licence

MIT (code). Data: CC BY 4.0.
