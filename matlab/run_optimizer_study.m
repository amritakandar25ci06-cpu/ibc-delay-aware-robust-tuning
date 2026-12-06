function S = run_optimizer_study(algs, seeds)
%RUN_OPTIMIZER_STUDY  Same robust formulation solved by RCO, PSO and DE.
%
%   S = run_optimizer_study({'rco','pso','de'}, 1:10)
%
%   - identical fitness (fitness_robust, worst case over the tuning
%     scenarios, delay-aware PM screening), bounds and population size;
%   - PSO and DE get the evaluation budget that RCO used in the same seed,
%     so all three spend the same number of simulations;
%   - every run is saved immediately (results/study_<alg>_seed<k>.mat), and
%     finished runs are skipped when the script is restarted;
%   - at the end: table of mean/std/best/worst J, worst-case PM over all
%     runs (n = 1 and n = 0), evaluations, time; Wilcoxon rank-sum p-values
%     of PSO and DE against RCO (needs the Statistics Toolbox); convergence
%     figure (best J vs evaluations, mean and range over the seeds).
%
%   Runs are distributed over the parallel pool (one run per worker).
%   Runtime with 4 workers and 0.15-s simulations: about 6-7 h for 30 runs.
%   Stop with Ctrl+C at any time; finished runs are kept and skipped later.
if nargin < 1, algs = {'rco','pso','de'}; end
if nargin < 2, seeds = 1:10; end
cfg = config_ibc();
init_ibc_workspace(cfg);
scen = make_scenarios(cfg, 'tune');
base = get_baseline(cfg, scen, 'robust');
budgetDefault = 260;                 % used if no RCO run exists for a seed

% ---------------- run the jobs ----------------
% Whole runs are distributed over the parallel workers (one run per worker,
% the 6 scenario simulations of each evaluation run serially inside it).
% This avoids the parsim overhead of every evaluation and is about 3x
% faster than parallelising the scenarios. Phase 1: RCO (sets the budget),
% phase 2: PSO and DE with the RCO budget of the same seed.
usePool = cfg.useParallel && ~isempty(ver('parallel'));
if usePool && isempty(gcp('nocreate')), parpool; end
for phase = 1:2
    if phase == 1, A = intersect(algs, {'rco'}, 'stable'); else, A = setdiff(algs, {'rco'}, 'stable'); end
    jobs = {};
    for a = 1:numel(A)
        for k = seeds
            if ~exist(fullfile(cfg.outDir, sprintf('study_%s_seed%d.mat', A{a}, k)), 'file')
                jobs(end+1,:) = {A{a}, k, budget(cfg, k, budgetDefault)}; %#ok<AGROW>
            end
        end
    end
    if isempty(jobs), continue; end
    fprintf('Phase %d: %d runs to do (%s)\n', phase, size(jobs,1), strjoin(unique(jobs(:,1))', ', '));
    if usePool
        % run in rounds of one job per worker and restart the workers after
        % each round, so that memory cannot build up over the night
        p = gcp; nW = p.NumWorkers;
        for j0 = 1:nW:size(jobs,1)
            jj = j0:min(j0+nW-1, size(jobs,1));
            sub = jobs(jj,:);
            parfor j = 1:numel(jj)
                one_run(sub(j,:), cfg, scen, base);
            end
            delete(gcp('nocreate')); parpool(nW);
        end
    else
        for j = 1:size(jobs,1)
            one_run(jobs(j,:), cfg, scen, base);
        end
    end
end

% ---------------- collect ----------------
R = struct('alg',{},'seed',{},'x',{},'J',{},'nEval',{},'time_s',{},'log',{},'pm1',{},'pm0',{});
for a = 1:numel(algs)
    for k = seeds
        f = fullfile(cfg.outDir, sprintf('study_%s_seed%d.mat', algs{a}, k));
        if exist(f, 'file'), L = load(f); R(end+1) = L.r; end %#ok<AGROW>
    end
end
S.runs = R;

% ---------------- summary table ----------------
names = unique({R.alg}, 'stable');
T = table();
for a = 1:numel(names)
    q = R(strcmp({R.alg}, names{a}));
    J = [q.J];
    row = table(string(names{a}), numel(q), mean(J), std(J), min(J), max(J), ...
        min([q.pm1]), min([q.pm0]), mean([q.nEval]), mean([q.time_s])/60, ...
        'VariableNames', {'alg','runs','J_mean','J_std','J_best','J_worst', ...
                          'PMmin_n1','PMmin_n0','evals','minutes'});
    T = [T; row]; %#ok<AGROW>
end
if any(strcmp(names,'rco')) && exist('ranksum','file')
    Jr = [R(strcmp({R.alg},'rco')).J];
    p = nan(height(T),1);
    for a = 1:numel(names)
        if ~strcmp(names{a},'rco'), p(a) = ranksum(Jr, [R(strcmp({R.alg},names{a})).J]); end
    end
    T.p_vs_RCO = p;
end
disp(T); S.table = T;
writetable(T, fullfile(cfg.outDir, 'study_summary.csv'));

% ---------------- convergence vs evaluations ----------------
fig = ieee_fig(3.5, 2.4); hold on; cols = lines(numel(names)); h = [];
for a = 1:numel(names)
    q = R(strcmp({R.alg}, names{a}));
    nMax = max([q.nEval]); B = nan(numel(q), nMax);
    for j = 1:numel(q)
        b = cummin(q(j).log(:,end)).'; B(j,1:numel(b)) = b; B(j,numel(b)+1:end) = b(end);
    end
    e = 1:nMax;
    fill([e fliplr(e)], [min(B,[],1) fliplr(max(B,[],1))], cols(a,:), ...
        'FaceAlpha', 0.15, 'EdgeColor', 'none');
    h(end+1) = plot(e, mean(B,1), 'Color', cols(a,:), 'LineWidth', 1.2); %#ok<AGROW>
end
grid on; xlabel('Evaluations'); ylabel('Best robust objective J');
legend(h, upper(names), 'Location', 'northeast'); box on;
save_fig(fig, fullfile(cfg.outDir, 'fig_study_convergence'));
save(fullfile(cfg.outDir, 'study_all.mat'), 'S');

end

% =====================================================================
function n = budget(cfg, seed, nDefault)
fr = fullfile(cfg.outDir, sprintf('study_rco_seed%d.mat', seed));
if exist(fr, 'file'), L2 = load(fr); n = L2.r.nEval; else, n = nDefault; end
end

function one_run(job, cfg, scen, base)
% one optimisation run on one worker; the result is saved immediately
alg = job{1}; k = job{2}; nB = job{3};
cfg.useParallel = false;                 % scenarios serially inside this worker
init_ibc_workspace(cfg);                 % model variables in this worker
load_system(cfg.model);
fobj = @(x) fitness_robust(x, cfg, scen, base);
nPop = cfg.rco.nPop;
opt = struct('seed', k, 'verbose', false);
t0 = tic;
switch alg
    case 'rco'
        o = cfg.rco; o.seed = k; o.verbose = false;
        [x, J, ~, info] = rco(fobj, cfg.tune.lb, cfg.tune.ub, nPop, cfg.rco.maxIt, o);
    case 'pso'
        [x, J, ~, info] = pso(fobj, cfg.tune.lb, cfg.tune.ub, nPop, nB, opt);
    case 'de'
        [x, J, ~, info] = de(fobj, cfg.tune.lb, cfg.tune.ub, nPop, nB, opt);
end
r = struct('alg', alg, 'seed', k, 'x', x, 'J', J, 'nEval', info.nEval, ...
    'time_s', toc(t0), 'log', info.log, ...
    'pm1', pm_worst(x, cfg, scen, 1), 'pm0', pm_worst(x, cfg, scen, 0));
save(fullfile(cfg.outDir, sprintf('study_%s_seed%d.mat', alg, k)), 'r');
bdclose('all'); try Simulink.sdi.clear; catch, end
fprintf('%s seed %d done: J = %.5g, PM(n=1) = %.1f deg, %d evals, %.1f min  [%s]\n', ...
    alg, k, J, r.pm1, r.nEval, r.time_s/60, datestr(now, 'HH:MM'));
end
