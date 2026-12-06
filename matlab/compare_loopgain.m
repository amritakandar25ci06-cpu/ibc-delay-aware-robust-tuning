function compare_loopgain(measCsv, g, loop, Vin)
%COMPARE_LOOPGAIN  Measured (C-HIL, firmware sine injection) vs predicted
%   (discrete model with delay) loop gain.
%
%   compare_loopgain('meas_inner_180V.csv', g, 'inner', 180)
%     measCsv : columns f_Hz, L_dB, L_deg  (g_inj_f, g_L_dB, g_L_deg from CCS)
%     g       : struct Kpv Kiv Kpi1 Kii1 Kpi2 Kii2 (gains in control.h)
%     loop    : 'inner' (phase 1, broken at d1) or 'outer' (broken at iref)
%   Prints the measured and predicted crossover and phase margin and saves
%   results/fig_loopgain_<loop>_<Vin>V.pdf/png
cfg = config_ibc();
M = readmatrix(measCsv); f = M(:,1); mdB = M(:,2); mph = M(:,3);
c2 = cfg; c2.ss.extraDelay = cfg.nDelay;
[Lo, Li1] = ibc_loops(g, Vin, cfg.nom.C, cfg.nom.L, cfg.nom.L, cfg.nom.R, c2);
L = Li1; if strcmpi(loop, 'outer'), L = Lo; end
fm = logspace(log10(min(f)/2), log10(min(2*max(f), 0.45/cfg.Ts_ctrl)), 400);
[mag, ph] = bode(L, 2*pi*fm); mag = squeeze(mag); ph = squeeze(ph);
ph = ph - 360*round((ph(1) - mph(1))/360);          % align phase wrapping
mph = unwrap(mph*pi/180)*180/pi;
fig = ieee_fig(3.5, 3.0);
subplot(2,1,1); semilogx(fm, 20*log10(mag), 'k-'); hold on;
semilogx(f, mdB, 'o', 'MarkerSize', 4, 'Color', [0.85 0.33 0.1]); grid on;
yline(0, ':'); ylabel('|L| (dB)');
legend('model (with delay)', 'C-HIL measured', 'Location', 'southwest', 'Box', 'off');
subplot(2,1,2); semilogx(fm, ph, 'k-'); hold on;
semilogx(f, mph, 'o', 'MarkerSize', 4, 'Color', [0.85 0.33 0.1]); grid on;
yline(-180, ':'); ylabel('\angle L (deg)'); xlabel('Frequency (Hz)');
save_fig(fig, fullfile(cfg.outDir, sprintf('fig_loopgain_%s_%dV', lower(loop), Vin)));
[~, pmM, ~, wcM] = margin(L);
k = find(diff(sign(mdB)) < 0, 1);                   % measured crossover by interpolation
if ~isempty(k)
    fc = 10^interp1(mdB(k:k+1), log10(f(k:k+1)), 0);
    pc = interp1(log10(f(k:k+1)), mph(k:k+1), log10(fc));
    fprintf('Measured : fc = %.0f Hz, PM = %.1f deg\n', fc, 180 + pc);
end
fprintf('Predicted: fc = %.0f Hz, PM = %.1f deg\n', wcM/2/pi, pmM);
end
