%FINAL_RUNS  Final simulation results for Section V (about 1 hour, no workers).
%   1) prints the representative gains (copy them into control.h, GAIN_SET 2)
%   2) small-signal margins with/without delay for all designs
%   3) switching-model comparison on all tolerance cases (+ figures)
%   4) Monte Carlo, 200 samples per design
% Log: results/final_log.txt
cfg = config_ibc();
diary(fullfile(cfg.outDir, 'final_log.txt')); diary on
fprintf('Started %s\n', datestr(now));
c = load_controllers(cfg);
for k = 1:numel(c)
    g = c(k).gains;
    fprintf('%-24s Kpv=%.4f Kiv=%.2f Kpi=%.4f Kii=%.1f\n', c(k).name, g.Kpv, g.Kiv, g.Kpi1, g.Kii1);
end
steps = {@() small_signal_margins, @() run_comparison, @() run_montecarlo(200)};
names = {'margins', 'comparison', 'Monte Carlo'};
for k = 1:numel(steps)
    fprintf('\n===== %s: start %s =====\n', names{k}, datestr(now, 'HH:MM'));
    try
        steps{k}(); close all; Simulink.sdi.clear;
        fprintf('===== %s: done %s =====\n', names{k}, datestr(now, 'HH:MM'));
    catch e
        fprintf(2, '===== %s FAILED: %s =====\n', names{k}, e.message);
    end
end
fprintf('\nAll finished %s\n', datestr(now)); diary off
