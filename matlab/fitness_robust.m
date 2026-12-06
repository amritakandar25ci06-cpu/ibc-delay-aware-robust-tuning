function [J, Js, M] = fitness_robust(x, cfg, scen, base)
%FITNESS_ROBUST  Multi-scenario fitness, normalised to conventional PI.
%
%   For scenario s (metrics of candidate m, conventional-PI metrics b):
%     J_s = w_itae * ITAE/ITAE_b
%         + w_rip  * 0.5*(Vpp_pre/Vpp_pre,b + Vpp_post/Vpp_post,b)
%         + w_dev  * dev/dev_b
%         + w_mis  * Mbar/max(Mbar_b, Mfloor)
%         + P * [ max(0, os - os_max) + max(0, rec - rec_max)/rec_max ]
%   J = max_s J_s                      ('max', worst case - default)
%   J = mean(J_s) + k*std(J_s)         ('meanstd')
%   J_s = 1 means "as good as conventional PI" in that scenario.
%   With cfg.fit.usePM: the averaged-model phase margins (outer and both
%   inner loops, 180 V and 250 V, every scenario) are checked first.
%   Unstable -> failCost, no simulation.  PM < pm_min -> penalty
%   P * (pm_min - PM)/pm_min added to every J_s.
w  = cfg.fit.w;
g  = expand_gains(x, cfg);
ns = numel(scen); Js = zeros(ns,1);
M = cell(ns,1);
pmPen = 0;
if cfg.fit.usePM
    c2 = cfg; c2.ss.extraDelay = cfg.fit.pmDelay;   % samples
    pmMin = inf;
    for s = 1:ns
        for v = [scen(s).Vin0 scen(s).Vin1]
            [Lo, Li1, Li2, Tcl] = ibc_loops(g, v, scen(s).C, scen(s).L1, scen(s).L2, scen(s).R0, c2);
            if ~isstable(Tcl)
                % graded cost: the further the poles lie outside the unit
                % circle, the higher the cost -> the search is led towards
                % the stable region instead of seeing a flat 1000
                r = max(abs(pole(Tcl)));
                J = cfg.fit.failCost * (1 + min(r - 1, 10)); Js(:) = J; return;
            end
            [~, p0] = margin(Lo); [~, p1] = margin(Li1); [~, p2] = margin(Li2);
            pmMin = min([pmMin p0 p1 p2]);
        end
    end
    pmPen = cfg.fit.penalty * max(0, cfg.fit.pm_min - pmMin)/cfg.fit.pm_min;
end
outs = run_sims(build_inputs(cfg, g, scen), cfg);
for s = 1:ns
    try
        m = compute_metrics(outs{s}, scen(s), cfg); M{s} = m;
    catch
        m = struct('ok', false); M{s} = m;     % simulation unusable (e.g. diverged)
    end
    if ~m.ok, Js(s) = cfg.fit.failCost; continue; end
    b = base(s);
    Mb = max(0.5*(b.M_pre + b.M_post), cfg.fit.Mfloor);
    Js(s) = w.itae   * m.ITAE / b.ITAE ...
          + w.ripple * 0.5*(m.Vpp_pre/b.Vpp_pre + m.Vpp_post/b.Vpp_post) ...
          + w.dev    * m.dev_V / max(b.dev_V, eps) ...
          + w.mis    * 0.5*(m.M_pre + m.M_post) / Mb ...
          + cfg.fit.penalty * ( max(0, m.os_pct - cfg.fit.os_max) ...
                              + max(0, m.rec_ms*1e-3 - cfg.fit.rec_max)/cfg.fit.rec_max ) ...
          + pmPen;
end
switch cfg.fit.aggregate
    case 'max',     J = max(Js);
    case 'meanstd', J = mean(Js) + cfg.fit.kstd*std(Js);
    otherwise,      error('Unknown aggregate "%s".', cfg.fit.aggregate);
end
end
