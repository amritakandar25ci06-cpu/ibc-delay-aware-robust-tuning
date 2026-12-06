function v = ibc_5mH_defaults(toBase)
%IBC_5MH_DEFAULTS  Parameters of the 5-mH model (same values as the Typhoon
%   model ibc_fullscale.tse and the firmware control.h). With toBase = true
%   (default) they are also written to the base workspace, so the model runs
%   by pressing Run and parsim can transfer them.
if nargin < 1, toBase = true; end
v = struct();
% ---- power stage (Typhoon: Vin_src, C_in, RL1/RL2, L1/L2, C_out, R_esr, R_main, K_load, R_add)
v.Vin0   = 180;        % [V] input before the input step
v.Vin1   = 250;        % [V] input after the step
v.t_vin  = 0.1;        % [s] input-step time
v.Cin    = 100e-6;     % [F] input capacitor
v.L1     = 5e-3;       % [H]
v.L2     = 5e-3;       % [H]
v.rL1    = 0.45;       % [ohm] winding resistance
v.rL2    = 0.45;
v.C_out  = 47e-6;      % [F]
v.rC     = 0.01;       % [ohm] ESR
v.R0     = 160;        % [ohm] load before t_load (160 = 1 kW, 320 = 50 %)
v.R1     = 160;        % [ohm] load after  t_load
v.t_load = 10;         % [s] load-step time (beyond Tstop = no load step)
% ---- switches: near-ideal, as the Typhoon "Boost" legs
v.Ron_sw = 1e-3;       % [ohm] MOSFET on-resistance
v.Ron_d  = 1e-3;       % [ohm] diode on-resistance
v.Vf_d   = 0;          % [V]   diode forward voltage
% ---- digital controller (firmware control.h)
v.fsw      = 20e3;     % [Hz] switching frequency (carrier)
v.Ts_ctrl  = 25e-6;    % [s] control period (double-update PWM); 50e-6 = single update
v.nDelay   = 1;        % [samples] computational delay (>= 1)
v.Vref     = 400;      % [V]
v.t_en     = 0.02;     % [s] start command (capacitors charged, PWM on, PIs reset)
v.Vref0    = 180;      % [V] start of the soft-start ramp
v.VrefSlew = 8000;     % [V/s] soft-start slope
v.IrefMax  = 4;        % [A] outer PI output limit (per phase)
v.Dmin     = 0.1;
v.Dmax     = 0.8;
v.pwm_en   = 1;        % 0 = gates off (used by the self-test)
% ---- ADC (12 bit, 3.0 V reference; set adcOn = 0 for ideal sensing)
v.adcOn  = 1;
v.q_v    = 3.0/4096/0.0059761;          % [V per LSB]  (about 0.123 V)
v.q_i    = 1.5*3.0/4096/0.4;            % [A per LSB]  (about 2.75 mA)
% ---- gains: 5-mH bring-up set (same as GAIN_SET 1 in control.h)
v.Kpv  = 0.0977; v.Kiv  = 50;
v.Kpi1 = 0.176;  v.Kii1 = 389;
v.Kpi2 = 0.176;  v.Kii2 = 389;
% ---- simulation
v.Tsim = 1e-6;         % [s] powergui / solver step
if toBase
    f = fieldnames(v);
    for k = 1:numel(f), assignin('base', f{k}, v.(f{k})); end
end
end
