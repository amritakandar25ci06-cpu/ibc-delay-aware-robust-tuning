function mdl = build_ibc_5mH(opt)
%BUILD_IBC_5MH  Build the Simulink model of the 1-kW two-phase interleaved
%   boost converter with the digital cascaded PI controller, matching the
%   Typhoon HIL model (ibc_fullscale.tse) and the firmware (control.h).
%
%   build_ibc_5mH            % creates and saves ibc_5mH.slx in the current folder
%   Normally you run SETUP_IBC_5MH instead: it builds the model, runs a short
%   self-test and fixes terminal orientations automatically if needed.
%
%   Power stage (Specialized Power Systems):
%     Controlled DC source (Vin0 -> Vin1 at t_vin) || C_in || Vin meter
%     phase k: IL_k meter -> rL_k + L_k -> switch node -> MOSFET to 0 V,
%              diode to the output
%     output : (rC + C_out) || load A (R0, closed before t_load)
%                           || load B (R1, closed after t_load) || Vout meter
%   Controller (all at Ts_ctrl, as the ISR):
%     start at t_en (PWM on, integrators reset, ramp from Vref0)
%     ZOH -> 12-bit quantiser -> outer PI (0..IrefMax) -> two inner PIs
%     (Dmin..Dmax) -> nDelay-sample delay -> triangular carriers 0/180 deg
%     -> gates.  Sampling instants = carrier-1 extremes (double update).
%   Logged (To Workspace, timeseries): Vout, IL1, IL2, Vin, d1, d2.
%   All values are workspace variables (see IBC_5MH_DEFAULTS), so the
%   Paper-2 scripts can change them with SimulationInput.setVariable.
%
%   opt.swapSrc / opt.swapFet  (false): swap the terminals of the source /
%   MOSFETs - set by SETUP_IBC_5MH if the self-test needs it.
%   opt.name ('ibc_5mH'): model name.
if nargin < 1, opt = struct(); end
if ~isfield(opt,'swapSrc'), opt.swapSrc = false; end
if ~isfield(opt,'swapFet'), opt.swapFet = false; end
if ~isfield(opt,'name'),    opt.name = 'ibc_5mH'; end
mdl = opt.name;

ibc_5mH_defaults(true);
if bdIsLoaded(mdl), close_system(mdl, 0); end
if exist([mdl '.slx'], 'file'), delete([mdl '.slx']); end
new_system(mdl); load_system('simulink'); load_system('sps_lib');
set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', ...
    'FixedStep', 'Tsim', 'StopTime', '0.15', 'SaveOutput', 'off', ...
    'SignalLogging', 'off', 'ReturnWorkspaceOutputs', 'on');
% the controller runs at Ts_ctrl and drives the PWM comparators at the solver
% step (slow -> fast, single task): allow the implicit rate transitions
set_param(mdl, 'SingleTaskRateTransMsg', 'none');
try set_param(mdl, 'EnableMultiTasking', 'off'); catch, end

% ---------------------------------------------------------------- helpers
    function h = blk(lib, name, pos, varargin)
        h = add_block(lib, [mdl '/' name], 'Position', pos, varargin{:});
    end
    function p = pp(name, k)            % k-th physical port: [LConn RConn]
        ph = get_param([mdl '/' name], 'PortHandles');
        c = [ph.LConn ph.RConn]; p = c(k);
    end
    function sg(a, b)                   % signal line 'blk/port' -> 'blk/port'
        add_line(mdl, a, b, 'autorouting', 'on');
    end
    function pw(n1, k1, n2, k2)         % physical connection
        add_line(mdl, pp(n1,k1), pp(n2,k2), 'autorouting', 'on');
    end
R = @(x,y,w,h) [x y x+w y+h];

% ---------------------------------------------------------------- powergui
blk('sps_lib/powergui', 'powergui', R(20,20,70,40));
set_param([mdl '/powergui'], 'SimulationMode', 'Discrete', 'SampleTime', 'Tsim');

% ---------------------------------------------------------------- source side
blk('simulink/Sources/Step', 'Vin step', R(20,200,30,30), ...
    'Time','t_vin','Before','Vin0','After','Vin1','SampleTime','0');
blk('sps_lib/Sources/Controlled Voltage Source', 'Vin_src', R(90,190,40,60));
try set_param([mdl '/Vin_src'], 'Source_Type', 'DC'); catch, end
sg('Vin step/1', 'Vin_src/1');
blk('sps_lib/Passives/Series RLC Branch', 'C_in', R(170,190,30,60), ...
    'BranchType','RC','Resistance','1e-3','Capacitance','Cin','Measurements','None');
blk('sps_lib/Sensors and Measurements/Voltage Measurement', 'Vin meter', R(230,190,30,60));
sP = 1; sN = 2; if opt.swapSrc, sP = 2; sN = 1; end
pw('Vin_src',sP, 'C_in',1);  pw('C_in',2, 'Vin_src',sN);
pw('Vin_src',sP, 'Vin meter',1); pw('Vin meter',2, 'Vin_src',sN);

% ---------------------------------------------------------------- phases
dP = 1; sS = 2; if opt.swapFet, dP = 2; sS = 1; end
for k = 1:2
    y0 = 80 + (k-1)*260; s = num2str(k);
    blk('sps_lib/Sensors and Measurements/Current Measurement', ['IL' s ' meter'], R(320,y0,40,30));
    blk('sps_lib/Passives/Series RLC Branch', ['RL' s], R(400,y0,60,30), ...
        'BranchType','RL','Resistance',['rL' s],'Inductance',['L' s],'Measurements','None');
    blk('sps_lib/Power Electronics/Mosfet', ['S' s], R(500,y0+60,40,50), ...
        'Ron','Ron_sw','Lon','0','Rd','Ron_d','Vfd','0','Rs','1e5','Cs','inf');
    blk('sps_lib/Power Electronics/Diode', ['D' s], R(580,y0,50,30), ...
        'Ron','Ron_d','Lon','0','Vf','Vf_d','Rs','1e5','Cs','inf');
    try set_param([mdl '/S' s], 'Measurements', 'off'); catch, end
    try set_param([mdl '/D' s], 'Measurements', 'off'); catch, end
    pw('Vin_src',sP, ['IL' s ' meter'],1);            % + side of the meter at Vin+
    pw(['IL' s ' meter'],2, ['RL' s],1);
    pw(['RL' s],2, ['S' s],dP);                       % switch node -> drain
    pw(['S' s],sS, 'Vin_src',sN);                     % source -> 0 V
    pw(['RL' s],2, ['D' s],1);                        % switch node -> anode
end

% ---------------------------------------------------------------- output side
blk('sps_lib/Passives/Series RLC Branch', 'C_out', R(700,200,30,60), ...
    'BranchType','RC','Resistance','rC','Capacitance','C_out','Measurements','None');
blk('sps_lib/Sensors and Measurements/Voltage Measurement', 'Vout meter', R(980,200,30,60));
pw('D1',2, 'D2',2);
pw('D1',2, 'C_out',1);  pw('C_out',2, 'Vin_src',sN);
pw('D1',2, 'Vout meter',1); pw('Vout meter',2, 'Vin_src',sN);
% load A (R0, closed before t_load) and load B (R1, closed after t_load)
ldN = {'A','B'}; ldR = {'R0','R1'}; gB = {'1','0'}; gA = {'0','1'};
for j = 1:2
    x0 = 780 + (j-1)*100; L = ldN{j};
    blk('simulink/Sources/Step', ['gate ' L], R(x0,90,30,30), ...
        'Time','t_load','Before',gB{j},'After',gA{j},'SampleTime','0');
    blk('sps_lib/Power Electronics/Ideal Switch', ['K_load ' L], R(x0,150,40,40), ...
        'Ron','1e-3','Rs','1e5','Cs','inf');
    try set_param([mdl '/K_load ' L], 'Measurements', 'off'); catch, end
    blk('sps_lib/Passives/Series RLC Branch', ['R_load ' L], R(x0,230,30,60), ...
        'BranchType','R','Resistance',ldR{j},'Measurements','None');
    sg(['gate ' L '/1'], ['K_load ' L '/1']);
    pw('D1',2, ['K_load ' L],1); pw(['K_load ' L],2, ['R_load ' L],1);
    pw(['R_load ' L],2, 'Vin_src',sN);
end
% reference node (optional - SPS needs none, but a ground keeps the drawing clear)
for gl = {'sps_lib/Utilities/Ground','powerlib/Elements/Ground'}
    try
        blk(gl{1}, 'Ground', R(150,300,20,20)); pw('Ground',1, 'Vin_src',sN); break;
    catch
    end
end

% ---------------------------------------------------------------- measurements
mx = {'Vout','Vout meter'; 'Vin','Vin meter'; 'IL1','IL1 meter'; 'IL2','IL2 meter'};
for j = 1:size(mx,1)
    nm = mx{j,1}; y = 420 + 50*j;
    blk('simulink/Math Operations/Gain', ['sgn_' nm], R(1060,y,30,30), 'Gain','1');
    sg([mx{j,2} '/1'], ['sgn_' nm '/1']);
    blk('simulink/Sinks/To Workspace', ['log_' nm], R(1130,y,60,25), ...
        'VariableName',nm,'SaveFormat','Timeseries','SampleTime','-1');
    sg(['sgn_' nm '/1'], ['log_' nm '/1']);
end

% ---------------------------------------------------------------- controller
cy = 700;
% sampling + ADC quantisation
q = {'Vout','q_v'; 'IL1','q_i'; 'IL2','q_i'};
for j = 1:3
    nm = q{j,1}; y = cy + 70*(j-1);
    blk('simulink/Discrete/Zero-Order Hold', ['ZOH ' nm], R(60,y,30,30), 'SampleTime','Ts_ctrl');
    blk('simulink/Discontinuities/Quantizer', ['ADC ' nm], R(120,y,30,30), ...
        'QuantizationInterval', ['max(' q{j,2} '*adcOn,1e-12)']);
    sg(['sgn_' nm '/1'], ['ZOH ' nm '/1']);
    sg(['ZOH ' nm '/1'], ['ADC ' nm '/1']);
end
% reference: soft-start ramp from Vref0 to Vref
blk('simulink/Sources/Ramp', 'Vref ramp', R(60,cy-90,30,30), ...
    'slope','VrefSlew','start','t_en','InitialOutput','Vref0');
% start command (g_cmd = 1 in the firmware): at t_en the PWM is enabled and
% all PI integrators are reset, after the capacitors have charged to Vin
blk('simulink/Sources/Step', 'start', R(20,cy-150,30,30), ...
    'Time','t_en','Before','0','After','1','SampleTime','Ts_ctrl');
blk('simulink/Discontinuities/Saturation', 'Vref limit', R(120,cy-90,30,30), ...
    'UpperLimit','Vref','LowerLimit','0');
sg('Vref ramp/1', 'Vref limit/1');
blk('simulink/Discrete/Zero-Order Hold', 'ZOH Vref', R(170,cy-90,30,30), 'SampleTime','Ts_ctrl');
sg('Vref limit/1', 'ZOH Vref/1');
blk('simulink/Math Operations/Sum', 'ev', R(230,cy,20,30), 'Inputs','+-');
sg('ZOH Vref/1', 'ev/1'); sg('ADC Vout/1', 'ev/2');
pid = 'simulink/Discrete/Discrete PID Controller';
blk(pid, 'PI_v', R(280,cy,60,30));
setPI([mdl '/PI_v'], 'Kpv', 'Kiv', '0', 'IrefMax', '0');
sg('ev/1', 'PI_v/1'); sg('start/1', 'PI_v/2');
for k = 1:2
    s = num2str(k); y = cy + 70*k;
    blk('simulink/Math Operations/Sum', ['ei' s], R(380,y,20,30), 'Inputs','+-');
    sg('PI_v/1', ['ei' s '/1']); sg(['ADC IL' s '/1'], ['ei' s '/2']);
    blk(pid, ['PI_i' s], R(430,y,60,30));
    setPI([mdl '/PI_i' s], ['Kpi' s], ['Kii' s], 'Dmin', 'Dmax', 'Dmin');
    sg(['ei' s '/1'], ['PI_i' s '/1']); sg('start/1', ['PI_i' s '/2']);
    blk('simulink/Discrete/Delay', ['delay' s], R(520,y,40,30), ...
        'DelayLength','nDelay','InitialCondition','Dmin','SampleTime','-1');
    sg(['PI_i' s '/1'], ['delay' s '/1']);
    % explicit slow (Ts_ctrl) -> fast (solver step) transition for the PWM
    blk('simulink/Signal Attributes/Rate Transition', ['RT' s], R(565,y,25,30), ...
        'OutPortSampleTime','Tsim');
    sg(['delay' s '/1'], ['RT' s '/1']);
    % carrier: phase 1 starts at 0 (counter zero), phase 2 at 1 (counter = TBPRD)
    if k == 1, yy = '[0 1 0]'; else, yy = '[1 0 1]'; end
    blk('simulink/Sources/Repeating Sequence', ['carrier' s], R(520,y+35,40,25), ...
        'rep_seq_t','[0 0.5 1]/fsw','rep_seq_y',yy);
    blk('simulink/Logic and Bit Operations/Relational Operator', ['cmp' s], R(600,y,30,40), ...
        'Operator','>');
    sg(['RT' s '/1'], ['cmp' s '/1']); sg(['carrier' s '/1'], ['cmp' s '/2']);
    blk('simulink/Logic and Bit Operations/Logical Operator', ['and' s], R(660,y,30,40), ...
        'Operator','AND','Inputs','3');
    sg(['cmp' s '/1'], ['and' s '/1']);
    blk('simulink/Signal Attributes/Data Type Conversion', ['gate' s], R(720,y,40,30), ...
        'OutDataTypeStr','double');
    sg(['and' s '/1'], ['gate' s '/1']);
    sg(['gate' s '/1'], ['S' s '/1']);
    blk('simulink/Sinks/To Workspace', ['log_d' s], R(600,y+50,60,25), ...
        'VariableName',['d' s],'SaveFormat','Timeseries','SampleTime','Ts_ctrl');
    sg(['delay' s '/1'], ['log_d' s '/1']);
end
blk('simulink/Sources/Constant', 'pwm_en', R(600,cy-60,40,25), ...
    'Value','pwm_en~=0','OutDataTypeStr','boolean');
sg('pwm_en/1', 'and1/2'); sg('pwm_en/1', 'and2/2');
blk('simulink/Signal Attributes/Data Type Conversion', 'start_bool', R(600,cy-110,40,25), ...
    'OutDataTypeStr','boolean');
sg('start/1', 'start_bool/1');
sg('start_bool/1', 'and1/3'); sg('start_bool/1', 'and2/3');

% MOSFET / diode measurement outputs are left unconnected (terminated)
term = find_system(mdl, 'SearchDepth', 1, 'Regexp', 'on', 'Name', '^(S|D|K_load )[12AB]$');
for j = 1:numel(term)
    phT = get_param(term{j}, 'PortHandles');
    for o = phT.Outport
        if get_param(o, 'Line') == -1
            tn = strrep([term{j} '_term'], [mdl '/'], '');
            tb = add_block('simulink/Sinks/Terminator', [mdl '/' tn], 'MakeNameUnique','on');
            tph = get_param(tb, 'PortHandles');
            add_line(mdl, o, tph.Inport(1));
        end
    end
end

% load the parameters automatically if the workspace has been cleared
set_param(mdl, 'InitFcn', 'if ~exist(''t_en'',''var''), ibc_5mH_defaults; end');
save_system(mdl);
fprintf('Saved %s.slx (swapSrc = %d, swapFet = %d).\n', mdl, opt.swapSrc, opt.swapFet);
end

% =====================================================================
function setPI(b, kp, ki, lo, hi, x0)
% Discrete parallel PI, forward-Euler integrator, output limits with
% clamping anti-windup, sample time Ts_ctrl  ->  y = Kp e + x,  x += Ki Ts e
set_param(b, 'Controller','PI', 'Form','Parallel', 'SampleTime','Ts_ctrl', ...
    'P',kp, 'I',ki, 'IntegratorMethod','Forward Euler', ...
    'InitialConditionForIntegrator', x0, ...
    'LimitOutput','on', 'UpperSaturationLimit',hi, 'LowerSaturationLimit',lo, ...
    'AntiWindupMode','clamping', 'ExternalReset','rising');
end
