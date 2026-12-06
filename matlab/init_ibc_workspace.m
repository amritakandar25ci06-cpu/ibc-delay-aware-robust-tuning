function init_ibc_workspace(cfg)
%INIT_IBC_WORKSPACE  Put nominal values and conventional gains in the base
%workspace so the model also runs by pressing Run, and so parsim can
%transfer them to the workers.
if exist('ibc_5mH_defaults','file'), ibc_5mH_defaults(true); end   % all model variables
assignin('base','Ts_ctrl',cfg.Ts_ctrl); assignin('base','nDelay',cfg.nDelay);
n = cfg.nom; g = cfg.conv;
v = struct('Kpv',g.Kpv,'Kiv',g.Kiv,'Kpi1',g.Kpi1,'Kii1',g.Kii1,'Kpi2',g.Kpi2,'Kii2',g.Kii2, ...
    'C',n.C,'L1',n.L,'L2',n.L,'Vin0',n.Vin0,'Vin1',n.Vin1,'t_vin',n.t_vin, ...
    'R0',n.R,'R1',n.R,'t_load',cfg.Tstop+1);
f = fieldnames(v);
for k = 1:numel(f)
    if isfield(cfg.knob, f{k}) && strcmp(cfg.knob.(f{k}){1}, 'var')
        assignin('base', cfg.knob.(f{k}){2}, v.(f{k}));
    end
end
load_system(cfg.model);
end
