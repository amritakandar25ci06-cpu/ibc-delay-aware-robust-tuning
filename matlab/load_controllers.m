function ctrl = load_controllers(cfg)
%LOAD_CONTROLLERS  Designs compared in the journal:
%   Conventional PI, RCO nominal (ablation), RCO robust without delay
%   (ablation) and RCO robust = representative run of the 10-seed study
%   (seed cfg.repSeed, default 1).
ctrl = struct('name', {'Conventional PI'}, 'tag', {'conv'}, 'gains', {cfg.conv});
v = {'nominal','RCO nominal'; 'robust_nodelay','RCO robust, no delay'};
for k = 1:size(v,1)
    f = fullfile(cfg.outDir, ['rco_' v{k,1} '_result.mat']);
    if exist(f, 'file')
        S = load(f, 'res');
        ctrl(end+1) = struct('name', v{k,2}, 'tag', ['rco_' v{k,1}], 'gains', S.res.gains); %#ok<AGROW>
    end
end
seed = 1; if isfield(cfg, 'repSeed'), seed = cfg.repSeed; end
f = fullfile(cfg.outDir, sprintf('study_rco_seed%d.mat', seed));
if exist(f, 'file')
    L = load(f, 'r');
    ctrl(end+1) = struct('name', 'RCO robust (proposed)', 'tag', 'rco_robust', ...
        'gains', expand_gains(L.r.x, cfg));
else
    f = fullfile(cfg.outDir, 'rco_robust_result.mat');
    S = load(f, 'res');
    ctrl(end+1) = struct('name', 'RCO robust (proposed)', 'tag', 'rco_robust', 'gains', S.res.gains);
end
end
