function res = optimize_RCO_robust(variant)
%OPTIMIZE_RCO_ROBUST  RCO tuning of the cascaded PI controller.
%
%   optimize_RCO_robust('robust')   % proposed: worst case over 6 scenarios
%   optimize_RCO_robust('nominal')  % ablation: nominal scenario only
%   optimize_RCO_robust('robust_nodelay')  % ablation: PM check without the delay
%
%   Both variants use the same gain vector, bounds, RCO settings and seed,
%   so the only difference is the scenario set inside the fitness.
%   Saves results/rco_<variant>_result.mat, rco_<variant>_log.csv and the
%   convergence figure.
if nargin < 1, variant = 'robust'; end
cfg = config_ibc();
init_ibc_workspace(cfg);
switch variant
    case 'robust',  scen = make_scenarios(cfg, 'tune');
    case 'nominal', scen = make_scenarios(cfg, 'nominal');
    case 'robust_nodelay'                   % ablation: margin check without the delay
        scen = make_scenarios(cfg, 'tune'); cfg.fit.pmDelay = 0;
    case 'pm35',    scen = make_scenarios(cfg, 'tune'); cfg.fit.pm_min = 35;   % tuning-choice variants
    case 'pm25',    scen = make_scenarios(cfg, 'tune'); cfg.fit.pm_min = 25;
    case 'equalw',  scen = make_scenarios(cfg, 'tune');
        cfg.fit.w = struct('itae',0.25,'ripple',0.25,'dev',0.25,'mis',0.25);
    case 'meanstd', scen = make_scenarios(cfg, 'tune'); cfg.fit.aggregate = 'meanstd';
    otherwise, error('unknown variant ''%s''.', variant);
end
bname = variant; if ~strcmp(variant, 'nominal'), bname = 'robust'; end
base = get_baseline(cfg, scen, bname);
fprintf('Baseline ready. Tuning (%s, %s, %d scenarios)...\n', variant, cfg.tune.mode, numel(scen));

fobj = @(x) fitness_robust(x, cfg, scen, base);
tic;
[xb, Jb, curve, info] = rco(fobj, cfg.tune.lb, cfg.tune.ub, cfg.rco.nPop, cfg.rco.maxIt, cfg.rco);
tRun = toc;

[~, Js] = fitness_robust(xb, cfg, scen, base);   % per-scenario cost of the winner
gains = expand_gains(xb, cfg);
res = struct('variant',variant,'mode',cfg.tune.mode,'x',xb,'J',Jb,'Js',Js, ...
    'gains',gains,'curve',curve,'nEval',info.nEval,'time_s',tRun, ...
    'scenarios',{{scen.name}},'cfg',cfg);
save(fullfile(cfg.outDir, ['rco_' variant '_result.mat']), 'res', 'info');

% evaluation log (for reproducibility / appendix)
d = numel(xb);
hdr = [{'eval','iter'}, arrayfun(@(k) sprintf('x%d',k), 1:d, 'UniformOutput', false), {'J'}];
writetable(array2table(info.log, 'VariableNames', hdr), ...
    fullfile(cfg.outDir, ['rco_' variant '_log.csv']));

fprintf('\n=== RCO (%s) ===\n', variant);
fprintf('Kpv = %.6g  Kiv = %.6g  Kpi1 = %.6g  Kii1 = %.6g  Kpi2 = %.6g  Kii2 = %.6g\n', ...
    gains.Kpv, gains.Kiv, gains.Kpi1, gains.Kii1, gains.Kpi2, gains.Kii2);
fprintf('J = %.6g   evaluations = %d   time = %.1f min\n', Jb, info.nEval, tRun/60);
for s = 1:numel(scen), fprintf('   %-14s J_s = %.4f\n', scen(s).name, Js(s)); end

% convergence figure
fig = ieee_fig(3.5, 2.2);
plot(0:cfg.rco.maxIt, curve, '-o', 'LineWidth', 1, 'MarkerSize', 3); grid on;
xlabel('Iteration'); ylabel('Best fitness J');
title(sprintf('RCO convergence (%s)', variant), 'FontWeight', 'normal');
save_fig(fig, fullfile(cfg.outDir, ['fig_convergence_' variant]));
end
