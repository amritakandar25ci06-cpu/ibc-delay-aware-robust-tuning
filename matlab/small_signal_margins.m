function T = small_signal_margins()
%SMALL_SIGNAL_MARGINS  Gain/phase margins and crossover of the outer and
%inner loops for every controller, at 180 V and 250 V, for the nominal
%plant and the C-L corner cases. Also plots the outer-loop Bode diagram.
%
%   Writes results/margins.csv and fig_bode_outer_<Vin>V.pdf/png
cfg  = config_ibc();
ctrl = load_controllers(cfg);
scen = make_scenarios(cfg, 'tune');                  % nominal + 5 corners
Vins = [cfg.nom.Vin0 cfg.nom.Vin1];

rows = {};
delays = [0 1];                                     % extra delay in samples: none / computational
for dl = delays
  cd = cfg; cd.ss.extraDelay = dl;
  for c = 1:numel(ctrl)
    for s = 1:numel(scen)
        for v = Vins
            sc = scen(s);
            [Lo, Li1, Li2, Tcl, op] = ibc_loops(ctrl(c).gains, v, sc.C, sc.L1, sc.L2, cfg.nom.R, cd);
            [GMo, PMo, ~, Wco] = margin(Lo);
            [GM1, PM1, ~, Wc1] = margin(Li1);
            [GM2, PM2, ~, Wc2] = margin(Li2);
            bw = bandwidth(Tcl);
            r = struct('controller', ctrl(c).name, 'delay_samples', dl, 'case', sc.name, 'Vin', v, ...
                'D', op.d1, 'f_rhpz_Hz', op.f_rhpz_Hz, ...
                'outer_GM_dB', db(GMo), 'outer_PM_deg', PMo, 'outer_fc_Hz', Wco/2/pi, ...
                'inner1_GM_dB', db(GM1), 'inner1_PM_deg', PM1, 'inner1_fc_Hz', Wc1/2/pi, ...
                'inner2_GM_dB', db(GM2), 'inner2_PM_deg', PM2, 'inner2_fc_Hz', Wc2/2/pi, ...
                'closed_loop_BW_Hz', bw/2/pi, 'stable', isstable(Tcl));
            rows{end+1,1} = r; %#ok<AGROW>
        end
    end
  end
end
T = struct2table(vertcat(rows{:}));
writetable(T, fullfile(cfg.outDir, 'margins.csv'));
disp(T(strcmp(T.case,'Nominal'), {'controller','delay_samples','Vin','outer_PM_deg','outer_GM_dB', ...
    'outer_fc_Hz','inner1_PM_deg','inner1_fc_Hz','f_rhpz_Hz','stable'}));

% worst-case margins over all corners
for dl = delays
  for c = 1:numel(ctrl)
    r = strcmp(T.controller, ctrl(c).name) & T.delay_samples == dl;
    fprintf('extra delay %d sample(s)  %-26s worst outer PM %6.1f deg, worst inner PM %6.1f deg, all stable: %d\n', ...
        dl, ctrl(c).name, min(T.outer_PM_deg(r)), min([T.inner1_PM_deg(r); T.inner2_PM_deg(r)]), all(T.stable(r)));
  end
end

% Bode of outer loop, nominal plant
f = logspace(1, log10(0.5/cfg.Ts_ctrl), 400)*2*pi;
for v = Vins
    fig = ieee_fig(3.5, 3.0);
    for c = 1:numel(ctrl)
        Lo = ibc_loops(ctrl(c).gains, v, cfg.nom.C, cfg.nom.L, cfg.nom.L, cfg.nom.R, cfg);   % with cfg.ss.extraDelay
        [mag, ph] = bode(Lo, f); mag = squeeze(mag); ph = squeeze(ph);
        subplot(2,1,1); semilogx(f/2/pi, db(mag), 'DisplayName', ctrl(c).name); hold on; grid on;
        subplot(2,1,2); semilogx(f/2/pi, ph); hold on; grid on;
    end
    subplot(2,1,1); ylabel('|L_v| (dB)'); yline(0, ':k', 'HandleVisibility', 'off');
    legend('Location', 'southwest', 'Box', 'off');
    title(sprintf('Outer voltage loop, V_{in} = %d V', v), 'FontWeight', 'normal');
    subplot(2,1,2); ylabel('Phase (deg)'); xlabel('Frequency (Hz)');
    yline(-180, ':k');
    save_fig(fig, fullfile(cfg.outDir, sprintf('fig_bode_outer_%dV', v))); close(fig);
end
end
