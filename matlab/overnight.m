%OVERNIGHT  Runs everything that needs no decision, one after another:
%   1) optimiser study (RCO done; PSO and DE)            ~6 h
%   2) ablation: RCO tuned on the nominal plant only      ~1 h
%   3) ablation: RCO robust, margin check without delay   ~1 h
% Each step saves its results; an error in one step does not stop the others.
% Start:  overnight        Log: results/overnight_log.txt
cfg0 = config_ibc();
diary(fullfile(cfg0.outDir, 'overnight_log.txt')); diary on
fprintf('Started %s\n', datestr(now));
steps = { @() run_optimizer_study({'rco','pso','de'}, 1:10), ...
          @() optimize_RCO_robust('nominal'), ...
          @() optimize_RCO_robust('robust_nodelay') };
names = {'optimiser study', 'RCO nominal', 'RCO robust without delay'};
for k = 1:numel(steps)
    fprintf('\n===== %s: start %s =====\n', names{k}, datestr(now, 'HH:MM'));
    try
        steps{k}(); close all;
        fprintf('===== %s: done %s =====\n', names{k}, datestr(now, 'HH:MM'));
    catch e
        fprintf(2, '===== %s FAILED: %s =====\n', names{k}, e.message);
    end
end
fprintf('\nAll finished %s\n', datestr(now)); diary off
