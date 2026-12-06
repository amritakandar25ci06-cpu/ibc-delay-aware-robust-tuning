function [T, S] = run_montecarlo(N)
%RUN_MONTECARLO  Statistical tolerance study: C, L1 and L2 drawn
%independently within +/-tol; the same samples are used for every
%controller. Each sample runs the 180 -> 250 V input-step test.
%
%   Writes results/mc_results.csv (every sample), results/mc_summary.csv
%   (mean, std, 95th percentile, worst case, pass rate) and box plots.
cfg = config_ibc();
if nargin < 1, N = cfg.mc.N; end
init_ibc_workspace(cfg);
ctrl = load_controllers(cfg);

rng(cfg.mc.seed);
switch cfg.mc.dist
    case 'uniform', dev = cfg.tol * (2*rand(N,3) - 1);
    case 'normal',  dev = max(min(cfg.tol/3 * randn(N,3), cfg.tol), -cfg.tol);
end
base = make_scenarios(cfg, 'nominal');
scen = repmat(base, N, 1);
for n = 1:N
    scen(n).name = sprintf('MC%03d', n);
    scen(n).C  = cfg.nom.C * (1 + dev(n,1));
    scen(n).L1 = cfg.nom.L * (1 + dev(n,2));
    scen(n).L2 = cfg.nom.L * (1 + dev(n,3));
end

rows = {};
for c = 1:numel(ctrl)
    fprintf('Monte Carlo: %s, %d samples...\n', ctrl(c).name, N);
    outs = run_sims(build_inputs(cfg, ctrl(c).gains, scen), cfg);
    for n = 1:N
        m = compute_metrics(outs{n}, scen(n), cfg);
        r = struct('controller', ctrl(c).name, 'sample', n, ...
            'dC_pct', dev(n,1)*100, 'dL1_pct', dev(n,2)*100, 'dL2_pct', dev(n,3)*100);
        f = fieldnames(m);
        for k = 1:numel(f), r.(f{k}) = m.(f{k}); end
        rows{end+1,1} = r; %#ok<AGROW>
    end
end
T = struct2table(vertcat(rows{:}));
writetable(T, fullfile(cfg.outDir, 'mc_results.csv'));

% ---- summary and pass rate ----
sp = cfg.spec; Vr = cfg.Vref;
pass = T.ok & T.Vpp_post <= sp.Vpp_pct/100*Vr & T.Vpp_pre <= sp.Vpp_pct/100*Vr ...
     & T.dev_pct <= sp.dev_pct & T.rec_ms <= sp.rec_ms ...
     & max(T.M_pre, T.M_post) <= sp.M_pct & T.err_pct <= sp.err_pct;
T.pass = pass;
key = {'ITAE','dev_pct','rec_ms','Vpp_pre','Vpp_post','M_pre','M_post'};
S = table();
for c = 1:numel(ctrl)
    r = strcmp(T.controller, ctrl(c).name);
    s = table({ctrl(c).name}, 'VariableNames', {'controller'});
    for k = 1:numel(key)
        x = T.(key{k})(r & T.ok);
        s.([key{k} '_mean']) = mean(x);
        s.([key{k} '_std'])  = std(x);
        s.([key{k} '_p95'])  = prctile(x, 95);
        s.([key{k} '_max'])  = max(x);
    end
    s.failed_runs = sum(r & ~T.ok);
    s.pass_rate_pct = 100*mean(pass(r));
    S = [S; s]; %#ok<AGROW>
end
writetable(S, fullfile(cfg.outDir, 'mc_summary.csv'));
disp(S(:, {'controller','pass_rate_pct','failed_runs','dev_pct_max','M_post_max','Vpp_pre_max'}));

% ---- box plots ----
lab = {'ITAE','Max deviation at step (%)','Recovery time (ms)', ...
       'V_o ripple p-p at 180 V (V)','V_o ripple p-p at 250 V (V)', ...
       'Mismatch M at 180 V (%)','Mismatch M at 250 V (%)'};
g = categorical(T.controller, {ctrl.name});
for k = 1:numel(key)
    fig = ieee_fig(3.5, 2.4);
    boxchart(g(T.ok), T.(key{k})(T.ok)); grid on; ylabel(lab{k});
    set(gca, 'XTickLabelRotation', 15);
    save_fig(fig, fullfile(cfg.outDir, ['fig_mc_' key{k}])); close(fig);
end
end
