function R = classical_design()
%CLASSICAL_DESIGN  Hand-style (classical) loop-shaping baseline for the journal.
%
%   What a careful designer would do without an optimiser:
%     * use the SAME discrete model with the one-sample delay (ibc_loops, n = 1),
%     * design at the NOMINAL plant only (L = 5 mH, C = 47 uF), 180 V and 250 V,
%     * PI zero one decade-half below crossover:  Ki = Kp * 2*pi*fc / 5,
%     * choose the highest crossover that still gives PM >= 45 deg and an
%       upper GM >= 6 dB at both input voltages, inner loops first, then the outer loop
%       outer crossover <= min(inner/5, f_RHPZ/5) (separation rule);
%       a second pass re-checks the inner loop with the outer loop closed.
%   Then the design is evaluated exactly like the other designs:
%     worst-case margins over S1-S6 (n = 0 and n = 1), worst-case cost J,
%     time-domain metrics in every tuning scenario, nominal performance and the
%     same 200-sample Monte Carlo as Table "mc".
%
%   Run:   R = classical_design      (about 15-25 min, serial mode is fine)
%   Output: results/classical_result.mat, results/classical.csv,
%           results/classical_scenarios.csv, results/classical_log.txt
cfg = config_ibc();
logf = fullfile(cfg.outDir, 'classical_log.txt');
if exist(logf, 'file'), delete(logf); end
diary(logf); cleanup = onCleanup(@() diary('off'));
fprintf('Classical design started %s\n', datestr(now));

PM_T = 45; GM_T = 6; ZR = 5;           % targets: phase margin, gain margin, zero ratio
c1 = cfg; c1.ss.extraDelay = 1;        % design WITH the computational delay
n = cfg.nom; Vs = [n.Vin0 n.Vin1];

g = cfg.conv;                          % start from the conventional outer loop
for pass = 1:2
    % ---------------- inner loops (both phases identical)
    best = [];
    fprintf('  inner sweep (fc Hz | Kpi | PM deg | GM dB):\n');
    for fc = 4000:-50:300
        [kp, ok, msg] = solve_gain(@(k) setI(g, k, k*2*pi*fc/ZR), @(gg, V) inner_loop(gg, V, n, c1), fc, Vs, [0.002 5]);
        if ~ok
            if mod(fc, 500) == 0, fprintf('   %5d  gain not found: %s\n', fc, msg); end
            continue;
        end
        gg = setI(g, kp, kp*2*pi*fc/ZR);
        [pm, gm] = worst_nominal(gg, Vs, n, c1, 'inner');
        if mod(fc, 250) == 0, fprintf('   %5d  %.4f  %6.1f  %6.1f\n', fc, kp, pm, gm); end
        if pm >= PM_T && gm >= GM_T, best = struct('fc', fc, 'g', gg, 'pm', pm, 'gm', gm); break; end
    end
    if isempty(best)
        if pass == 1, error('No inner-loop crossover meets PM %d deg / GM %d dB.', PM_T, GM_T); end
        fprintf('pass %d inner: no crossover meets the targets with the outer loop closed; keeping pass-1 inner gains\n', pass);
        break;
    end
    g = best.g;
    fprintf('pass %d inner: fc = %4d Hz  Kpi = %.4f  Kii = %.1f  PM = %.1f deg  GM = %.1f dB (nominal, n=1)\n', ...
        pass, best.fc, g.Kpi1, g.Kii1, best.pm, best.gm);
    fci = best.fc;
    % ---------------- outer loop
    best = [];
    fprintf('  outer sweep (fc Hz | Kpv | PM deg | GM dB):\n');
    % classical separation rule: outer crossover at most 1/5 of the inner one
    % and at most 1/5 of the lowest RHP-zero frequency (2.05 kHz at 180 V)
    fmax = 10*floor(min(fci/5, 2050/5)/10);
    for fc = fmax:-10:30
        [kp, ok, msg] = solve_gain(@(k) setV(g, k, k*2*pi*fc/ZR), @(gg, V) outer_loop(gg, V, n, c1), fc, Vs, [0.0005 5]);
        if ~ok
            if mod(fc, 100) == 0, fprintf('   %5d  gain not found: %s\n', fc, msg); end
            continue;
        end
        gg = setV(g, kp, kp*2*pi*fc/ZR);
        [pm, gm] = worst_nominal(gg, Vs, n, c1, 'outer');
        if mod(fc, 50) == 0, fprintf('   %5d  %.4f  %6.1f  %6.1f\n', fc, kp, pm, gm); end
        if pm >= PM_T && gm >= GM_T, best = struct('fc', fc, 'g', gg, 'pm', pm, 'gm', gm); break; end
    end
    if isempty(best), error('No outer-loop crossover meets PM %d deg / GM %d dB.', PM_T, GM_T); end
    g = best.g;
    fprintf('pass %d outer: fc = %4d Hz  Kpv = %.4f  Kiv = %.1f  PM = %.1f deg  GM = %.1f dB (nominal, n=1)\n', ...
        pass, best.fc, g.Kpv, g.Kiv, best.pm, best.gm);
    fcv = best.fc;
end
x = [g.Kpv g.Kiv g.Kpi1 g.Kii1];
fprintf('\nClassical gains: Kpv = %.4f  Kiv = %.2f  Kpi = %.4f  Kii = %.1f  (fc inner %d Hz, outer %d Hz)\n', ...
    x, fci, fcv);
inb = x >= cfg.tune.lb & x <= cfg.tune.ub;
if ~all(inb), fprintf('Note: gains %s lie outside the optimiser bounds.\n', mat2str(find(~inb))); end

% ---------------- worst-case margins over the six tuning scenarios
scen = make_scenarios(cfg, 'tune');
[o1, i1, gi1] = worst_margins(g, cfg, scen, 1);
[o0, i0]      = worst_margins(g, cfg, scen, 0);
fprintf('Worst case S1-S6, 180/250 V: outer PM %.1f deg | inner PM n=0 %.1f deg | inner PM n=1 %.1f deg, GM %.1f dB\n', ...
    o1, i0, i1, gi1);

% ---------------- worst-case cost J (same fitness and baseline as the study)
base = get_baseline(cfg, scen, 'robust');
[J, Js] = fitness_robust(x, cfg, scen, base);
fprintf('Worst-case cost J = %.3f  (per scenario: %s)\n', J, mat2str(round(Js(:)', 3)));

% ---------------- time-domain metrics in every tuning scenario
outs = run_sims(build_inputs(cfg, g, scen), cfg);
rows = {};
for s = 1:numel(scen)
    try
        m = compute_metrics(outs{s}, scen(s), cfg);
        rows(end+1,:) = {scen(s).name, m.dev_pct, m.rec_ms, max(m.Vpp_pre, m.Vpp_post), ...
            max(m.M_pre, m.M_post), m.os_pct, m.ITAE}; %#ok<AGROW>
        fprintf('  %-12s dev %.2f%%  rec %.2f ms  Vpp %.2f V  M %.2f%%  OS %.2f%%\n', scen(s).name, ...
            m.dev_pct, m.rec_ms, max(m.Vpp_pre, m.Vpp_post), max(m.M_pre, m.M_post), m.os_pct);
    catch e
        fprintf(2, '  %s: metrics failed (%s)\n', scen(s).name, e.message);
    end
end
TS = cell2table(rows, 'VariableNames', {'scenario','dev_pct','rec_ms','Vpp_max','M_max','os_pct','ITAE'});
writetable(TS, fullfile(cfg.outDir, 'classical_scenarios.csv'));
Simulink.sdi.clear;

% ---------------- nominal performance (same quantities as Table "nom")
sn = make_scenarios(cfg, 'nominal');
on = run_sims(build_inputs(cfg, g, sn), cfg);
mn = compute_metrics(on{1}, sn(1), cfg);
fprintf('Nominal: ITAE %.4f  OS %.2f%%  dev %.2f%%  rec %.2f ms  Vpp %.2f/%.2f V  M %.2f/%.2f%%\n', ...
    mn.ITAE, mn.os_pct, mn.dev_pct, mn.rec_ms, mn.Vpp_pre, mn.Vpp_post, mn.M_pre, mn.M_post);
Simulink.sdi.clear;

% ---------------- Monte Carlo, same 200 samples as the other designs
mc = mc_for_gains(g, 200, cfg); Simulink.sdi.clear;
fprintf('Monte Carlo (median/p95/max): M %s %%  Vpp %s V  dev %s %%  rec %s ms  failed %d\n', ...
    mat2str(round(mc.M, 2)), mat2str(round(mc.Vpp, 2)), mat2str(round(mc.dev, 2)), mat2str(round(mc.rec, 2)), mc.failed);

R = struct('gains', g, 'x', x, 'fc_inner', fci, 'fc_outer', fcv, 'outerPM', o1, ...
    'innerPM_n0', i0, 'innerPM_n1', i1, 'innerGM_n1', gi1, 'J', J, 'Js', Js, ...
    'nominal', mn, 'mc', mc);
save(fullfile(cfg.outDir, 'classical_result.mat'), 'R');
T = table({'classical'}, x(1), x(2), x(3), x(4), fci, fcv, o1, i0, i1, gi1, J, ...
    mn.ITAE, mn.os_pct, mn.dev_pct, mn.rec_ms, mn.Vpp_pre, mn.Vpp_post, mn.M_pre, mn.M_post, ...
    mc.M(1), mc.M(2), mc.M(3), mc.Vpp(1), mc.Vpp(2), mc.Vpp(3), mc.dev(1), mc.dev(2), mc.dev(3), ...
    mc.rec(1), mc.rec(2), mc.rec(3), mc.ITAE(1), mc.ITAE(2), mc.ITAE(3), mc.failed, ...
    'VariableNames', {'design','Kpv','Kiv','Kpi','Kii','fc_inner_Hz','fc_outer_Hz','outerPM','innerPM_n0', ...
    'innerPM_n1','innerGM_n1','Jworst','ITAE','os_pct','dev_pct','rec_ms','Vpp_180','Vpp_250','M_180','M_250', ...
    'MC_M_med','MC_M_p95','MC_M_max','MC_Vpp_med','MC_Vpp_p95','MC_Vpp_max','MC_dev_med','MC_dev_p95', ...
    'MC_dev_max','MC_rec_med','MC_rec_p95','MC_rec_max','MC_ITAE_med','MC_ITAE_p95','MC_ITAE_max','MC_failed'});
writetable(T, fullfile(cfg.outDir, 'classical.csv'));
fprintf('\nClassical design finished %s. Send: classical.csv, classical_scenarios.csv, classical_log.txt\n', datestr(now));
end

% =====================================================================
function g = setI(g, kp, ki), g.Kpi1 = kp; g.Kii1 = ki; g.Kpi2 = kp; g.Kii2 = ki; end
function g = setV(g, kp, ki), g.Kpv = kp; g.Kiv = ki; end

function L = inner_loop(g, V, n, c), [~, L] = ibc_loops(g, V, n.C, n.L, n.L, n.R, c); end
function L = outer_loop(g, V, n, c), L = ibc_loops(g, V, n.C, n.L, n.L, n.R, c); end

function [kp, ok, msg] = solve_gain(mk, loopfun, fc, Vs, kr)
% Kp that puts the crossover at fc for the lower input voltage (the binding one).
% |L| is nearly proportional to Kp, so a few multiplicative updates converge.
w = 2*pi*fc; ok = false; kp = NaN; msg = '';
try
    k = sqrt(kr(1)*kr(2));
    for it = 1:30
        m = abs(squeeze(freqresp(loopfun(mk(k), Vs(1)), w)));
        m = m(1);
        if ~isfinite(m) || m <= 0, msg = 'non-finite |L|'; return; end
        k = min(max(k/m, kr(1)), kr(2));
        if abs(20*log10(m)) < 0.05, break; end
    end
    kp = k; ok = abs(20*log10(m)) < 0.5;
    if ~ok, msg = sprintf('|L| = %.1f dB at the gain limit', 20*log10(m)); end
catch e
    msg = e.message;
end
end

function [pm, gm] = worst_nominal(g, Vs, n, c, which)
pm = inf; gm = inf;
for V = Vs
    [Lo, L1, ~, Tcl] = ibc_loops(g, V, n.C, n.L, n.L, n.R, c);
    if ~isstable(Tcl), pm = -inf; gm = -inf; return; end
    if strcmp(which, 'inner'), L = L1; else, L = Lo; end
    [P, G] = pm_gm_up(L);
    pm = min(pm, P); gm = min(gm, G);
end
end

function [po, pi_, gi] = worst_margins(g, cfg, scen, nd)
c = cfg; c.ss.extraDelay = nd;
po = inf; pi_ = inf; gi = inf;
for s = 1:numel(scen)
    for V = [scen(s).Vin0 scen(s).Vin1]
        [Lo, L1, L2, Tcl] = ibc_loops(g, V, scen(s).C, scen(s).L1, scen(s).L2, scen(s).R0, c);
        if ~isstable(Tcl), po = -inf; pi_ = -inf; gi = -inf; return; end
        [~, p0] = margin(Lo); [~, p1] = margin(L1); [~, p2] = margin(L2);
        [~, g1] = pm_gm_up(L1); [~, g2] = pm_gm_up(L2);
        po = min(po, p0); pi_ = min([pi_ p1 p2]); gi = min([gi g1 g2]);
    end
end
end

function [pm, gmUp] = pm_gm_up(L)
% Phase margin, and the UPPER gain margin (how much the gain may INCREASE).
% With the other loops closed, the broken loop can also cross -180 deg at low
% frequency; margin() then reports a negative "gain-reduction" margin, which
% is not the margin a classical design targets (the closed loop is stable).
a = allmargin(L);
pm = min([a.PhaseMargin(:); inf]);
gu = a.GainMargin(a.GainMargin > 1);
if isempty(gu), gmUp = inf; else, gmUp = 20*log10(min(gu)); end
end
