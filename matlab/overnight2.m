%OVERNIGHT2  Remaining simulation work for Section V (about 5 hours, no workers).
%   1) tuning-choice variants (RCO, seed 1): PM limit 35 / 25 deg, equal
%      weights, mean+std aggregate
%   2) for the proposed design and each variant: worst-case PM (n = 1),
%      worst J_s and a 200-sample Monte Carlo  -> results/variants.csv
%   3) stability maps of the inner-loop gains at 180 V and 250 V
% Each step is skipped if its result file exists; errors do not stop the run.
% Log: results/overnight2_log.txt
cfg = config_ibc();
diary(fullfile(cfg.outDir, 'overnight2_log.txt')); diary on
fprintf('Started %s\n', datestr(now));
vars = {'pm35', 'pm25', 'equalw', 'meanstd'};
for k = 1:numel(vars)
    f = fullfile(cfg.outDir, ['rco_' vars{k} '_result.mat']);
    if exist(f, 'file'), fprintf('%s exists, skipped\n', vars{k}); continue; end
    fprintf('\n===== variant %s: start %s =====\n', vars{k}, datestr(now, 'HH:MM'));
    try
        optimize_RCO_robust(vars{k}); close all; Simulink.sdi.clear;
    catch e
        fprintf(2, 'variant %s FAILED: %s\n', vars{k}, e.message);
    end
end

fprintf('\n===== variant evaluation: start %s =====\n', datestr(now, 'HH:MM'));
scen = make_scenarios(cfg, 'tune');
L = load(fullfile(cfg.outDir, 'study_rco_seed1.mat'), 'r');
names = [{'proposed'}, vars]; X = {L.r.x}; Jw = L.r.J;
for k = 1:numel(vars)
    f = fullfile(cfg.outDir, ['rco_' vars{k} '_result.mat']);
    if exist(f, 'file'), S = load(f, 'res'); X{end+1} = S.res.x; Jw(end+1) = max(S.res.Js); %#ok<AGROW>
    else, X{end+1} = []; Jw(end+1) = NaN; end %#ok<AGROW>
end
rows = {};
for k = 1:numel(names)
    if isempty(X{k}), continue; end
    try
        g = expand_gains(X{k}, cfg);
        pm = pm_worst(X{k}, cfg, scen, 1);
        mc = mc_for_gains(g, 200, cfg); Simulink.sdi.clear;
        rows(end+1,:) = {names{k}, g.Kpv, g.Kiv, g.Kpi1, g.Kii1, pm, Jw(k), ...
            mc.M(3), mc.Vpp(3), mc.dev(2), mc.dev(3), mc.rec(3), mc.failed}; %#ok<AGROW>
        fprintf('%-9s PM=%.1f  Jworst=%.3f  MC: Mmax=%.2f%% Vppmax=%.2fV devmax=%.2f%%\n', ...
            names{k}, pm, Jw(k), mc.M(3), mc.Vpp(3), mc.dev(3));
    catch e
        fprintf(2, 'evaluation %s FAILED: %s\n', names{k}, e.message);
    end
end
T = cell2table(rows, 'VariableNames', {'variant','Kpv','Kiv','Kpi','Kii','PMmin_n1','Jworst', ...
    'MC_Mmax','MC_Vppmax','MC_dev_p95','MC_devmax','MC_recmax','MC_failed'});
writetable(T, fullfile(cfg.outDir, 'variants.csv')); disp(T);

fprintf('\n===== stability maps: start %s =====\n', datestr(now, 'HH:MM'));
try
    c = load_controllers(cfg); gp = c(end).gains;
    d = struct('name', {c.name}, 'Kpi', arrayfun(@(z) z.gains.Kpi1, c, 'UniformOutput', false), ...
                                 'Kii', arrayfun(@(z) z.gains.Kii1, c, 'UniformOutput', false));
    for v = [180 250], stability_map(gp.Kpv, gp.Kiv, d, v); close all; end
catch e
    fprintf(2, 'stability map FAILED: %s\n', e.message);
end
fprintf('\nAll finished %s\n', datestr(now)); diary off
