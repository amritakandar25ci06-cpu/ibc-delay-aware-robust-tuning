function replot_stability_map(Vin)
%REPLOT_STABILITY_MAP  Redraws the stability map from the saved grid
%   (results/stability_map_<Vin>V.mat) without recomputing. Takes seconds.
%   Fixes the shading of the first version (colour limits were automatic,
%   so a grid with a single value was drawn fully shaded) and adds the
%   30-deg contour of the worst-case margin.
%     replot_stability_map(180); replot_stability_map(250)
if nargin < 1, Vin = 180; end
cfg = config_ibc();
S = load(fullfile(cfg.outDir, sprintf('stability_map_%dV.mat', Vin)));
PM = S.PM; PM(isinf(PM)) = 90;                 % no crossover -> large margin
PMw = min(PM, [], 3);                          % worst over the six scenarios
fprintf('Vin = %d V: worst-case PM on the grid from %.1f to %.1f deg; %d of %d points >= %d deg\n', ...
    Vin, min(PMw(:)), max(PMw(:)), nnz(PMw >= cfg.fit.pm_min), numel(PMw), cfg.fit.pm_min);
ctrl = load_controllers(cfg);
for c = 1:numel(ctrl)
    g = ctrl(c).gains;
    [~, a] = min(abs(S.kp - g.Kpi1)); [~, b] = min(abs(S.ki - g.Kii1));
    fprintf('  %-28s Kpi %.3f Kii %6.1f -> worst PM at nearest grid point %.1f deg\n', ...
        ctrl(c).name, g.Kpi1, g.Kii1, PMw(b, a));
end
fig = ieee_fig(3.5, 2.8); hold on;
ok = double(PMw >= cfg.fit.pm_min);
imagesc(S.kp, S.ki, ok); colormap([1 1 1; 0.85 0.92 1]); clim([0 1]);
set(gca, 'YDir', 'normal');
cols = lines(numel(S.scen));
for s = 1:numel(S.scen)
    contour(S.kp, S.ki, PM(:,:,s), [0 0], 'Color', cols(s,:), 'LineWidth', 1, ...
        'DisplayName', S.scen(s).name);
end
contour(S.kp, S.ki, PMw, [cfg.fit.pm_min cfg.fit.pm_min], 'k--', 'LineWidth', 1.2, ...
    'DisplayName', sprintf('Worst PM = %d^\\circ', cfg.fit.pm_min));
mk = {'o','s','^','d'};
for c = 1:numel(ctrl)
    g = ctrl(c).gains;
    plot(g.Kpi1, g.Kii1, mk{1+mod(c-1,4)}, 'MarkerSize', 6, 'MarkerFaceColor', 'k', ...
        'Color', 'k', 'DisplayName', ctrl(c).name);
end
xlabel('K_{pi}'); ylabel('K_{ii}'); box on; axis tight;
legend('Location', 'northeastoutside', 'Box', 'off');
title(sprintf('V_{in} = %d V', Vin), 'FontWeight', 'normal');
save_fig(fig, fullfile(cfg.outDir, sprintf('fig_stability_map_%dV_v2', Vin)));
end
