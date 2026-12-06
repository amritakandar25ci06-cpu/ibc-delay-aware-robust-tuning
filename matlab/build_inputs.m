function in = build_inputs(cfg, gains, scen)
%BUILD_INPUTS  One Simulink.SimulationInput per scenario for given gains.
for s = numel(scen):-1:1
    sc = scen(s);
    x = Simulink.SimulationInput(cfg.model);
    x = x.setModelParameter('StopTime', num2str(cfg.Tstop));
    if isfield(cfg,'simMode'), x = x.setModelParameter('SimulationMode', cfg.simMode); end
    vals = struct('Kpv',gains.Kpv,'Kiv',gains.Kiv, ...
        'Kpi1',gains.Kpi1,'Kii1',gains.Kii1,'Kpi2',gains.Kpi2,'Kii2',gains.Kii2, ...
        'C',sc.C,'L1',sc.L1,'L2',sc.L2,'Vin0',sc.Vin0,'Vin1',sc.Vin1, ...
        't_vin',sc.t_vin,'R0',sc.R0,'R1',sc.R1,'t_load',sc.t_load);
    if ~cfg.loadStep.enabled
        vals = rmfield(vals, {'R1','t_load'});
    end
    f = fieldnames(vals);
    for k = 1:numel(f)
        if ~isfield(cfg.knob, f{k}), continue; end
        x = set_knob(x, cfg.knob.(f{k}), vals.(f{k}));
    end
    in(s) = x;
end
end

function x = set_knob(x, knob, v)
switch knob{1}
    case 'var'
        x = x.setVariable(knob{2}, v);
    case 'block'
        x = x.setBlockParameter(knob{2}, knob{3}, sprintf('%.12g', v));
    otherwise
        error('Knob type must be ''var'' or ''block''.');
end
end
