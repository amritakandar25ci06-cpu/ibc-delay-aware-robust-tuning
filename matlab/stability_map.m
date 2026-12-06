function stability_map(Kpv, Kiv, designs, Vin)
%STABILITY_MAP  Stable region of the inner-loop gains (Kpi, Kii) on the
%   discrete model with the computational delay, for the nominal plant and
%   each tuning corner, with the outer gains fixed.
%
%   stability_map(Kpv, Kiv, designs, Vin)
%     designs : struct array with fields name, Kpi, Kii  (markers on the map)
%     Vin     : 180 (default) or 250
%   Example:
%     d = struct('name',{'RCO nominal','RCO robust'}, 'Kpi',{0.30,0.18}, 'Kii',{600,350});
%     stability_map(0.0977, 50, d, 180)
%   Shaded: region where the smallest phase margin (outer + inner loops)
%   is >= 30 deg; contour lines: PM = 0 (stability boundary) per scenario.
%   Writes results/fig_stability_map_<Vin>V.pdf/png
if nargin < 4, Vin = 180; end
if nargin < 3, designs = struct('name',{},'Kpi',{},'Kii',{}); end
cfg  = config_ibc();
scen = make_scenarios(cfg, 'tune');
c2 = cfg; c2.ss.extraDelay = cfg.fit.pmDelay;
kp = linspace(cfg.tune.lb(3), max([cfg.tune.ub(3), [designs.Kpi]*1.1]), 60);
ki = linspace(cfg.tune.lb(4), max([cfg.tune.ub(4), [designs.Kii]*1.1]), 60);
PM = nan(numel(ki), numel(kp), numel(scen));
for s = 1:numel(scen)
    sc = scen(s);
    for a = 1:numel(kp)
        for b = 1:numel(ki)
            g = struct('Kpv',Kpv,'Kiv',Kiv,'Kpi1',kp(a),'Kii1',ki(b),'Kpi2',kp(a),'Kii2',ki(b));
            [Lo, Li1, Li2, Tcl] = ibc_loops(g, Vin, sc.C, sc.L1, sc.L2, sc.R0, c2);
            if ~isstable(Tcl), PM(b,a,s) = -1; continue; end
            [~, p0] = margin(Lo); [~, p1] = margin(Li1); [~, p2] = margin(Li2);
            PM(b,a,s) = min([p0 p1 p2]);
        end
    end
    fprintf('%s done\n', sc.name);
end
fig = ieee_fig(3.5, 2.8); hold on;
ok = all(PM >= cfg.fit.pm_min, 3);
imagesc(kp, ki, ok); set(gca,'YDir','normal'); colormap([1 1 1; 0.85 0.92 1]);
cols = lines(numel(scen));
for s = 1:numel(scen)
    contour(kp, ki, PM(:,:,s), [0 0], 'Color', cols(s,:), 'LineWidth', 1, ...
        'DisplayName', scen(s).name);
end
mk = {'o','s','^','d','v'};
for j = 1:numel(designs)
    plot(designs(j).Kpi, designs(j).Kii, mk{1+mod(j-1,5)}, 'MarkerSize', 6, ...
        'MarkerFaceColor', 'k', 'Color', 'k', 'DisplayName', designs(j).name);
end
xlabel('K_{pi}'); ylabel('K_{ii}'); box on; axis tight;
legend('Location','northeastoutside','Box','off');
title(sprintf('Inner-loop gains, V_{in} = %d V (shaded: PM \\geq %d^\\circ in all scenarios)', ...
    Vin, cfg.fit.pm_min), 'FontWeight','normal');
save_fig(fig, fullfile(cfg.outDir, sprintf('fig_stability_map_%dV', Vin)));
save(fullfile(cfg.outDir, sprintf('stability_map_%dV.mat', Vin)), 'kp','ki','PM','scen');
end
