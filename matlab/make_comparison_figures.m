function make_comparison_figures(T, W, ctrl, cfg)
%MAKE_COMPARISON_FIGURES  Overlay waveforms and bar charts for the paper.
od = cfg.outDir; te = cfg.nom.t_vin;
sty = {'-', '--', '-.', ':'}; col = lines(numel(ctrl));
col(1,:) = [0.45 0.45 0.45];                         % conventional = grey

% 1) Vout nominal: full run + start-up zoom + input-step zoom
t0 = cfg.met.tStart;                                   % plots start at the start command
spans = {[t0 cfg.Tstop], [t0 t0+0.05], [te-0.005 te+0.03]};
names = {'fig_vout_full', 'fig_vout_startup', 'fig_vout_step'};
for z = 1:3
    fig = ieee_fig(3.5, 2.2); hold on; box on; grid on;
    for c = 1:numel(ctrl)
        k = key(ctrl(c), 'Nominal'); if ~isfield(W, k), continue; end
        [t, v] = cut(W.(k).t, W.(k).v, spans{z});
        plot(t*1e3, v, sty{min(c,4)}, 'Color', col(c,:), 'DisplayName', ctrl(c).name);
    end
    yline(cfg.Vref, ':k', 'HandleVisibility', 'off');
    xlabel('Time (ms)'); ylabel('V_o (V)'); legend('Location', 'best', 'Box', 'off');
    save_fig(fig, fullfile(od, names{z})); close(fig);
end

% 2) Load step
if cfg.loadStep.enabled
    fig = ieee_fig(3.5, 2.2); hold on; box on; grid on;
    tl = cfg.loadStep.t;
    for c = 1:numel(ctrl)
        k = key(ctrl(c), 'Load step'); if ~isfield(W, k), continue; end
        [t, v] = cut(W.(k).t, W.(k).v, [tl-0.005 tl+0.03]);
        plot(t*1e3, v, sty{min(c,4)}, 'Color', col(c,:), 'DisplayName', ctrl(c).name);
    end
    xlabel('Time (ms)'); ylabel('V_o (V)'); legend('Location', 'best', 'Box', 'off');
    save_fig(fig, fullfile(od, 'fig_vout_loadstep')); close(fig);
end

% 3) Phase currents, unequal inductors (one panel per controller)
fig = ieee_fig(3.5, 1.2*numel(ctrl) + 0.4);
for c = 1:numel(ctrl)
    subplot(numel(ctrl), 1, c); hold on; box on; grid on;
    k = key(ctrl(c), 'L1+20 L2-20'); if ~isfield(W, k), continue; end
    [t, i1] = cut(W.(k).t1, W.(k).i1, [cfg.Tstop-1e-3 cfg.Tstop]);
    [u, i2] = cut(W.(k).t2, W.(k).i2, [cfg.Tstop-1e-3 cfg.Tstop]);
    plot(t*1e3, i1, '-', u*1e3, i2, '--');
    ylabel('i_L (A)'); title(ctrl(c).name, 'FontWeight', 'normal');
    if c == 1, legend('i_{L1}', 'i_{L2}', 'Location', 'best', 'Box', 'off'); end
end
xlabel('Time (ms)');
save_fig(fig, fullfile(od, 'fig_il_mismatch')); close(fig);

% 4) Bar charts across robustness cases
cases = unique(T.case, 'stable');
cases = cases(~strcmp(cases, 'Load step'));
metr  = {'Vpp_post', 'dev_pct', 'rec_ms', 'M_post', 'ITAE'};
ylab  = {'V_o ripple p-p at 250 V (V)', 'Max deviation at step (%)', ...
         'Recovery time (ms)', 'Current mismatch M (%)', 'ITAE'};
for q = 1:numel(metr)
    Y = nan(numel(cases), numel(ctrl));
    for c = 1:numel(ctrl)
        for s = 1:numel(cases)
            r = strcmp(T.controller, ctrl(c).name) & strcmp(T.case, cases{s});
            if any(r), Y(s,c) = T.(metr{q})(r); end
        end
    end
    fig = ieee_fig(7.16, 2.4);                       % double column
    b = bar(Y, 'grouped');
    for c = 1:numel(b), b(c).FaceColor = col(c,:); end
    set(gca, 'XTick', 1:numel(cases), 'XTickLabel', cases, 'XTickLabelRotation', 30);
    ylabel(ylab{q}); grid on; legend({ctrl.name}, 'Location', 'best', 'Box', 'off');
    save_fig(fig, fullfile(od, ['fig_bar_' metr{q}])); close(fig);
end
end

function k = key(c, caseName)
k = matlab.lang.makeValidName([c.tag '_' caseName]);
end

function [t, y] = cut(t, y, span)
i = t >= span(1) & t <= span(2); t = t(i); y = y(i);
end
