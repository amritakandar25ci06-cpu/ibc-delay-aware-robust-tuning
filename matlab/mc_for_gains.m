function S = mc_for_gains(g, N, cfg)
%MC_FOR_GAINS  Monte Carlo (same samples and seed as run_montecarlo) for one gain set.
%   Returns median / p95 / max of M, ripple, step deviation, recovery and ITAE.
if nargin < 3, cfg = config_ibc(); end
rng(cfg.mc.seed);
switch cfg.mc.dist
    case 'uniform', dev = cfg.tol * (2*rand(N,3) - 1);
    case 'normal',  dev = max(min(cfg.tol/3 * randn(N,3), cfg.tol), -cfg.tol);
end
base = make_scenarios(cfg, 'nominal'); scen = repmat(base, N, 1);
for n = 1:N
    scen(n).name = sprintf('MC%03d', n);
    scen(n).C  = cfg.nom.C * (1 + dev(n,1));
    scen(n).L1 = cfg.nom.L * (1 + dev(n,2));
    scen(n).L2 = cfg.nom.L * (1 + dev(n,3));
end
outs = run_sims(build_inputs(cfg, g, scen), cfg);
M = nan(N,1); V = M; D = M; R = M; I = M; ok = false(N,1);
for n = 1:N
    try
        m = compute_metrics(outs{n}, scen(n), cfg); ok(n) = m.ok;
        M(n) = max(m.M_pre, m.M_post); V(n) = max(m.Vpp_pre, m.Vpp_post);
        D(n) = m.dev_pct; R(n) = m.rec_ms; I(n) = m.ITAE;
    catch
    end
end
q = @(x) [median(x,'omitnan') prctile(x,95) max(x)];
S = struct('M', q(M), 'Vpp', q(V), 'dev', q(D), 'rec', q(R), 'ITAE', q(I), 'failed', sum(~ok));
end
