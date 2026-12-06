function base = get_baseline(cfg, scen, tag)
%GET_BASELINE  Conventional-PI metrics for each scenario (cached in results/).
f = fullfile(cfg.outDir, ['baseline_' tag '.mat']);
if exist(f, 'file')
    S = load(f);
    if isequal({S.scen.name}, {scen.name}) && isequal(S.gains, cfg.conv) && S.Tstop == cfg.Tstop
        base = S.base; return;
    end
end
fprintf('Running conventional-PI baseline on %d scenarios...\n', numel(scen));
outs = run_sims(build_inputs(cfg, cfg.conv, scen), cfg);
for s = numel(scen):-1:1
    base(s) = compute_metrics(outs{s}, scen(s), cfg);
    if ~base(s).ok
        error('Conventional PI failed in scenario "%s" - check the model mapping.', scen(s).name);
    end
end
gains = cfg.conv; Tstop = cfg.Tstop; %#ok<NASGU>
save(f, 'base', 'scen', 'gains', 'Tstop');
end
