function prepare_model(src, dst)
%PREPARE_MODEL  Make a copy of interleavedfinal_PI that the scripts can drive.
%
%   prepare_model                     % reads interleavedfinal_PI.slx,
%                                     % writes interleavedfinal_PI_robust.slx
%   Your original model is NOT modified.
%
%   What it does (block names taken from your R2024b model):
%     PID Controller   (outer, Vout)     P,I  -> Kpv,  Kiv
%     PID Controller1  (phase 1, IL1)    P,I  -> Kpi1, Kii1
%     PID Controller2  (phase 2, IL2)    P,I  -> Kpi2, Kii2
%     Cout                Capacitance     -> C_out
%     Series RLC Branch3  Inductance      -> L1   (phase 1, measured as IL1, R = 0.1 ohm)
%     Series RLC Branch   Inductance      -> L2   (phase 2, measured as IL2, R = 0.005 ohm)
%     Step (input voltage) Before/After/Time -> Vin0 / Vin1 / t_vin
%     Series RLC Branch1 (load) Resistance   -> R_main
%   and adds a load step in parallel with the load:
%     Ideal Switch + resistor R_add, gate = Step(t_load, gL0 -> gL1)
%   With R_main = R_add = 320 ohm and gate = 1 the load is 160 ohm (1 kW),
%   exactly as before. gL0 = 0, gL1 = 1 gives a 50 % -> 100 % load step.
%   If the automatic wiring fails, the load step is skipped and the
%   README explains how to add it by hand (2 minutes).
if nargin < 1, src = 'interleavedfinal_PI'; end
if nargin < 2, dst = 'interleavedfinal_PI_robust'; end

load_system(src);
if bdIsLoaded(dst), close_system(dst, 0); end
save_system(src, dst);                 % copy under the new name
m = dst;
B = @(name) [m '/' name];

set_param(B('PID Controller'),  'P', 'Kpv',  'I', 'Kiv');
set_param(B('PID Controller1'), 'P', 'Kpi1', 'I', 'Kii1');
set_param(B('PID Controller2'), 'P', 'Kpi2', 'I', 'Kii2');
set_param(B('Cout'),               'Capacitance', 'C_out');
set_param(B('Series RLC Branch3'), 'Inductance',  'L1');
set_param(B('Series RLC Branch'),  'Inductance',  'L2');
set_param(B('Step'), 'Before', 'Vin0', 'After', 'Vin1', 'Time', 't_vin');
set_param(B('Series RLC Branch1'), 'Resistance', 'R_main');

% workspace values so the copy runs immediately (conventional PI, nominal)
v = struct('Kpv',0.1,'Kiv',500,'Kpi1',0.8,'Kii1',500,'Kpi2',0.8,'Kii2',500, ...
    'C_out',47e-6,'L1',12.375e-3,'L2',12.375e-3,'Vin0',180,'Vin1',250,'t_vin',0.4, ...
    'R_main',320,'R_add',320,'gL0',1,'gL1',1,'t_load',10);
f = fieldnames(v);
for k = 1:numel(f), assignin('base', f{k}, v.(f{k})); end

ok = add_load_step(m);
if ~ok
    set_param(B('Series RLC Branch1'), 'Resistance', 'R_main');
    assignin('base', 'R_main', 160);
    fprintf(2, ['Load step NOT added automatically. Either add it by hand (README, step 1b)\n' ...
                'or set cfg.loadStep.enabled = false in config_ibc.m.\n']);
end
save_system(m);
fprintf('Saved %s.slx. Press Run once: it should behave like Paper 1 conventional PI.\n', m);
open_system(m);
end

function ok = add_load_step(m)
ok = false; added = {};
try
    ld  = [m '/Series RLC Branch1'];
    pos = get_param(ld, 'Position');
    sw = add_block('sps_lib/Power Electronics/Ideal Switch', [m '/LoadStep Switch'], ...
        'MakeNameUnique', 'on', 'Position', pos + [90 0 110 10]);   added{end+1} = sw;
    ra = add_block('sps_lib/Passives/Series RLC Branch', [m '/LoadStep R'], ...
        'MakeNameUnique', 'on', 'Position', pos + [200 0 200 0]);  added{end+1} = ra;
    g  = add_block('simulink/Sources/Step', [m '/LoadStep Gate'], ...
        'MakeNameUnique', 'on', 'Position', [pos(1)+40 pos(2)-70 pos(1)+70 pos(2)-40]); added{end+1} = g;
    set_param(ra, 'BranchType', 'R', 'Resistance', 'R_add', 'Measurements', 'None');
    set_param(g,  'Time', 't_load', 'Before', 'gL0', 'After', 'gL1');
    try set_param(sw, 'Measurements', 'off'); catch, end
    pl = get_param(ld, 'PortHandles'); ps = get_param(sw, 'PortHandles');
    pr = get_param(ra, 'PortHandles'); pg = get_param(g,  'PortHandles');
    add_line(m, pl.LConn(1), ps.LConn(1), 'autorouting', 'on');   % load (+) -> switch
    add_line(m, ps.RConn(1), pr.LConn(1), 'autorouting', 'on');   % switch -> R_add
    add_line(m, pr.RConn(1), pl.RConn(1), 'autorouting', 'on');   % R_add -> load (-)
    add_line(m, pg.Outport(1), ps.Inport(1), 'autorouting', 'on'); % gate
    ok = true;
    fprintf('Load step added (Ideal Switch + R_add in parallel with the load).\n');
catch ME
    fprintf(2, 'Automatic load-step wiring failed: %s\n', ME.message);
    for k = numel(added):-1:1           % remove the partly added blocks
        try
            lh = get_param(added{k}, 'LineHandles');
            c = struct2cell(lh); c = [c{:}]; c = c(c > 0);
            if ~isempty(c), delete_line(c); end
            delete_block(added{k});
        catch
        end
    end
end
end
