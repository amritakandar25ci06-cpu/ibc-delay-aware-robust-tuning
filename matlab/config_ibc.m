function cfg = config_ibc()
%CONFIG_IBC  All settings for robust multi-scenario RCO tuning of the
%two-phase interleaved boost converter - JOURNAL, 5-mH model ibc_5mH.slx
%(same parameters as the Typhoon model and the firmware).
%
%   Edit the blocks marked  >>> EDIT  to match your Simulink model.
%   Everything else can stay at its default for a first run.

%% >>> EDIT: model and signals ------------------------------------------
cfg.model          = 'ibc_5mH';               % built by setup_ibc_5mH
cfg.simMode        = 'normal';  % 'accelerator' if accel_test shows a speed-up
cfg.Tstop          = 0.15;    % [s] sim length (start 20 ms, step at 0.1 s + 50 ms)
cfg.Vref           = 400;     % [V]
cfg.fs             = 20e3;    % [Hz] switching frequency
cfg.useParallel    = true;    % parsim (Parallel Computing Toolbox); false = serial
cfg.useFastRestart = false;   % keep false: L/C values are usually non-tunable

% Names of the logged signals (To Workspace blocks or signal logging).
cfg.sig.Vout = 'Vout';
cfg.sig.IL1  = 'IL1';
cfg.sig.IL2  = 'IL2';

%% >>> EDIT: how each quantity is set in the model -----------------------
% {'var', name}            -> SimulationInput.setVariable(name, value)
% {'block', path, param}   -> SimulationInput.setBlockParameter(path, param, value)
% Easiest: type these variable names into the block dialogs once (see README).
m = cfg.model;
cfg.knob.Kpv  = {'var','Kpv'};    % outer voltage PI  (or {'block',[m '/PID Controller'],'P'})
cfg.knob.Kiv  = {'var','Kiv'};    %                   (or {'block',[m '/PID Controller'],'I'})
cfg.knob.Kpi1 = {'var','Kpi1'};   % phase-1 current PI
cfg.knob.Kii1 = {'var','Kii1'};
cfg.knob.Kpi2 = {'var','Kpi2'};   % phase-2 current PI
cfg.knob.Kii2 = {'var','Kii2'};
cfg.knob.C    = {'var','C_out'};  % output capacitance [F]
cfg.knob.L1   = {'var','L1'};     % phase-1 inductance [H]
cfg.knob.L2   = {'var','L2'};     % phase-2 inductance [H]
cfg.knob.Vin0 = {'var','Vin0'};   % input voltage before step [V]
cfg.knob.Vin1 = {'var','Vin1'};   % input voltage after step  [V]
cfg.knob.t_vin= {'var','t_vin'};  % input-step time [s]
cfg.knob.R0   = {'var','R0'};     % load before load step [ohm]
cfg.knob.R1   = {'var','R1'};     % load after load step  [ohm]
cfg.knob.t_load={'var','t_load'}; % load-step time [s]
cfg.loadStep.enabled = true;      % false if the model has no load step
cfg.loadStep.R0      = 320;       % 50 % load before the step (as in the C-HIL test)
cfg.loadStep.R1      = 160;       % 100 % load after the step
cfg.loadStep.t       = 0.1;

%% Nominal plant (journal, 5 mH) -----------------------------------------------
cfg.nom.C    = 47e-6;
cfg.nom.L    = 5e-3;
cfg.nom.R    = cfg.Vref^2/1000;   % 160 ohm at 1 kW
cfg.nom.Vin0 = 180;
cfg.nom.Vin1 = 250;
cfg.nom.t_vin= 0.1;
cfg.tol      = 0.20;              % +/-20 % passive tolerance

%% Conventional PI baseline ------------------------------------------------
% Paper-1 gains (outer 0.1/500, inner 0.8/500 for 12.375 mH) with the inner
% gains scaled by the inductance ratio 5/12.375, so the inner crossover is kept.
cfg.conv = struct('Kpv',0.1,'Kiv',500,'Kpi1',0.323,'Kii1',202,'Kpi2',0.323,'Kii2',202);

%% Tuning set-up -----------------------------------------------------------
% 'all4' : x = [Kpv Kiv Kpi Kii]  (both phases share inner gains - recommended)
% 'all6' : x = [Kpv Kiv Kpi1 Kii1 Kpi2 Kii2]
% 'outer': x = [Kpv Kiv]          (inner loops fixed at conventional, as Paper 1)
cfg.tune.mode = 'all4';
switch cfg.tune.mode
    case 'all4',  % physically meaningful ranges for 5 mH, 25 us, 1-sample delay:
                  % inner crossover Kpi*Vo/(2 pi L) up to about 4 kHz (beyond that
                  % the delay alone removes the margin); integral zero below fc
                  cfg.tune.lb = [0.01    5   0.02   20];
                  cfg.tune.ub = [0.30  1000  0.30  1500];
    case 'all6',  cfg.tune.lb = [0.01   50  0.05   10 0.05   10];
                  cfg.tune.ub = [1    2000  5    5000 5    5000];
    case 'outer', cfg.tune.lb = [0.01   50];
                  cfg.tune.ub = [1    2000];
end

%% Fitness (normalised to conventional PI in every scenario) --------------
cfg.fit.w.itae   = 0.40;   % ITAE
cfg.fit.w.ripple = 0.20;   % output-voltage ripple (pre- and post-event)
cfg.fit.w.dev    = 0.25;   % peak deviation after the disturbance
cfg.fit.w.mis    = 0.15;   % phase-current mismatch index M
cfg.fit.aggregate = 'max'; % 'max' (worst case) or 'meanstd'
cfg.fit.kstd     = 1;      % used when aggregate = 'meanstd'
cfg.fit.os_max   = 2;      % [%] overshoot limit -> penalty above
cfg.fit.rec_max  = 5e-3;   % [s] recovery-time limit -> penalty above
cfg.fit.penalty  = 10;     % penalty weight
cfg.fit.failCost = 1e3;    % cost of a failed / unstable simulation
cfg.fit.Mfloor   = 0.5;    % [%] floor for M normalisation
% Stability constraint from the averaged small-signal model (needs Control
% System Toolbox). Checked at 180 V and 250 V for every tuning scenario
% BEFORE simulating: unstable candidates get failCost without any Simulink
% run, candidates below pm_min get a penalty.
cfg.fit.usePM    = true;
cfg.fit.pm_min   = 30;     % [deg] minimum phase margin, outer and inner loops
cfg.fit.pmDelay  = 1;      % [samples] computational delay in this check
                           %   1 = proposed (delay-aware); 0 = ablation 'no delay'

%% RCO settings --------------------------------------------------------------
cfg.rco.nPop   = 10;
cfg.rco.maxIt  = 10;
cfg.rco.k      = 5;        % number of random foragers (top-ranked cranes)
cfg.rco.pDance = 0.5;      % probability that a crane joins the dance step
cfg.rco.u      = 1;        % dance step coefficient
cfg.rco.seed   = 1;        % same seed as Paper 1 rerun

%% Metrics -------------------------------------------------------------------
cfg.met.tStart = 0.02;      % [s] start command (= t_en): metrics and ITAE from here
cfg.met.dt      = 1e-6;    % [s] resampling step for metrics
cfg.met.Tw      = 2e-3;    % [s] steady-state window (40 switching periods)
cfg.met.evWin   = 0.05;    % [s] window after an event for dip/peak/recovery
cfg.met.recBand = 0.01;    % recovery band, fraction of Vref (1 %)
cfg.met.setBand = 0.02;    % settling band, fraction of Vref (2 %)

%% Monte Carlo ---------------------------------------------------------------
cfg.mc.N    = 300;
cfg.mc.dist = 'uniform';   % 'uniform' within +/-tol, or 'normal' (3 sigma = tol, truncated)
cfg.mc.seed = 2026;
% Pass/fail specification used for the pass rate
cfg.spec.Vpp_pct = 1.0;    % output ripple p-p  <= 1 % of Vref
cfg.spec.dev_pct = 2.0;    % peak deviation after disturbance <= 2 %
cfg.spec.rec_ms  = 5.0;    % recovery time <= 5 ms
cfg.spec.M_pct   = 5.0;    % current mismatch <= 5 %
cfg.spec.err_pct = 0.5;    % steady-state error <= 0.5 %

%% Digital controller and parasitics (must match ibc_5mH_defaults.m) ---------
cfg.Ts_ctrl = 25e-6;         % [s] 25e-6 double update, 50e-6 single update
cfg.nDelay  = 1;             % [samples] delay in the Simulink model
cfg.par = struct('rL1',0.45,'rL2',0.45,'Rsw',1e-3,'Rd',1e-3,'Vf',0, ...
                 'rC',0.01,'IrefMax',4);

%% Small-signal (averaged model) ----------------------------------------------
cfg.ss.irefMode = 'per_phase'; % outer PI output = reference of EACH phase ('total' -> split /2)
cfg.ss.extraDelay = 1;         % [samples] used by ibc_loops (fitness sets it from fit.pmDelay)

%% Output ----------------------------------------------------------------------
cfg.outDir = fullfile(pwd,'results');
if ~exist(cfg.outDir,'dir'), mkdir(cfg.outDir); end
end
