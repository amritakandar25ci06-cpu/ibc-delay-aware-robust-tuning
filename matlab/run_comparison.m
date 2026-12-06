function T = run_comparison()
%RUN_COMPARISON  Conventional PI vs RCO (nominal) vs RCO (robust) on every
%validation case: nominal, C+/-20 %, L+/-20 %, four combined C-L corners,
%two unequal-inductor cases and the load step.
%
%   Writes results/results_comparison.csv, results/waveforms_comparison.mat
%   and paper-ready figures (PDF + PNG).
cfg  = config_ibc();
init_ibc_workspace(cfg);
ctrl = load_controllers(cfg);
scen = make_scenarios(cfg, 'test');
keep = {'Nominal','L1+20 L2-20','Load step','C-20 L-20'};   % waveforms to store

rows = {}; W = struct();
for c = 1:numel(ctrl)
    fprintf('Simulating %s on %d cases...\n', ctrl(c).name, numel(scen));
    outs = run_sims(build_inputs(cfg, ctrl(c).gains, scen), cfg);
    for s = 1:numel(scen)
        m = compute_metrics(outs{s}, scen(s), cfg);
        r = struct('controller', ctrl(c).name, 'case', scen(s).name, ...
            'C_uF', scen(s).C*1e6, 'L1_mH', scen(s).L1*1e3, 'L2_mH', scen(s).L2*1e3);
        r = catstruct(r, m);
        rows{end+1,1} = r; %#ok<AGROW>
        if any(strcmp(scen(s).name, keep)) && ~isempty(outs{s})
            key = matlab.lang.makeValidName([ctrl(c).tag '_' scen(s).name]);
            W.(key) = grab(outs{s}, cfg);
        end
    end
end
T = struct2table(vertcat(rows{:}));
writetable(T, fullfile(cfg.outDir, 'results_comparison.csv'));
ctrlNames = {ctrl.name}; caseNames = {scen.name}; %#ok<NASGU>
save(fullfile(cfg.outDir, 'waveforms_comparison.mat'), 'W', 'ctrlNames', 'caseNames', 'ctrl');

% ---- compact table for the paper (nominal case) ----
nom = T(strcmp(T.case, 'Nominal'), {'controller','ITAE','os_pct','tr_ms','ts_ms', ...
      'dev_pct','rec_ms','Vpp_pre','Vpp_post','M_pre','M_post'});
disp(nom);
writetable(nom, fullfile(cfg.outDir, 'table_nominal.csv'));

make_comparison_figures(T, W, ctrl, cfg);
end

function w = grab(out, cfg)
[w.t,  w.v ] = get_signal(out, cfg.sig.Vout);
[w.t1, w.i1] = get_signal(out, cfg.sig.IL1);
[w.t2, w.i2] = get_signal(out, cfg.sig.IL2);
end

function s = catstruct(a, b)
s = a; f = fieldnames(b);
for k = 1:numel(f), s.(f{k}) = b.(f{k}); end
end
