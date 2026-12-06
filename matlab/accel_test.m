function accel_test()
%ACCEL_TEST  Is Simulink accelerator mode faster for ibc_5mH, with identical results?
%   Runs the nominal 0.15-s case in normal and accelerator mode (the first
%   accelerator run includes the one-time compilation, so it runs twice).
ibc_5mH_defaults(true);
mdl = 'ibc_5mH'; load_system(mdl);
modes = {'normal','accelerator','accelerator'}; t = zeros(1,3); V = cell(1,3);
for k = 1:3
    in = Simulink.SimulationInput(mdl);
    in = in.setModelParameter('StopTime','0.15','SimulationMode',modes{k});
    tic; o = sim(in); t(k) = toc;
    v = o.get('Vout'); V{k} = squeeze(v.Data);
    fprintf('%-12s run %d: %6.1f s\n', modes{k}, k, t(k));
end
n = min(numel(V{1}), numel(V{3}));
fprintf('\nmax |Vout difference| normal vs accelerator: %.3g V\n', max(abs(V{1}(1:n) - V{3}(1:n))));
fprintf('speed-up: %.2fx\n', t(1)/t(3));
if t(1)/t(3) > 1.3
    fprintf('-> worth it: set cfg.simMode = ''accelerator'' in config_ibc.m\n');
else
    fprintf('-> not worth it: keep cfg.simMode = ''normal''\n');
end
end
