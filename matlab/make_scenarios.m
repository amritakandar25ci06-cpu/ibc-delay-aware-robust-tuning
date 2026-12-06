function scen = make_scenarios(cfg, set)
%MAKE_SCENARIOS  Scenario lists.
%   'nominal' : nominal plant only (RCO tuned at nominal - ablation)
%   'tune'    : 6 corner scenarios used inside the robust fitness
%   'test'    : full validation list for the comparison tables
n = cfg.nom; t = cfg.tol;
Cn = n.C; Ln = n.L;
off = cfg.Tstop + 1;               % event time beyond the end = no event

S = @(name,C,L1,L2) struct('name',name,'C',C,'L1',L1,'L2',L2, ...
    'Vin0',n.Vin0,'Vin1',n.Vin1,'t_vin',n.t_vin, ...
    'R0',n.R,'R1',n.R,'t_load',off,'t_event',n.t_vin);

switch lower(set)
    case 'nominal'
        scen = S('Nominal', Cn, Ln, Ln);
    case 'tune'
        scen = [ S('Nominal',          Cn,       Ln,       Ln)
                 S('C-20 L-20',        Cn*(1-t), Ln*(1-t), Ln*(1-t))
                 S('C-20 L+20',        Cn*(1-t), Ln*(1+t), Ln*(1+t))
                 S('C+20 L-20',        Cn*(1+t), Ln*(1-t), Ln*(1-t))
                 S('C+20 L+20',        Cn*(1+t), Ln*(1+t), Ln*(1+t))
                 S('L1+20 L2-20',      Cn,       Ln*(1+t), Ln*(1-t)) ];
    case 'test'
        scen = [ S('Nominal',          Cn,       Ln,       Ln)
                 S('C-20',             Cn*(1-t), Ln,       Ln)
                 S('C+20',             Cn*(1+t), Ln,       Ln)
                 S('L-20',             Cn,       Ln*(1-t), Ln*(1-t))
                 S('L+20',             Cn,       Ln*(1+t), Ln*(1+t))
                 S('C-20 L-20',        Cn*(1-t), Ln*(1-t), Ln*(1-t))
                 S('C-20 L+20',        Cn*(1-t), Ln*(1+t), Ln*(1+t))
                 S('C+20 L-20',        Cn*(1+t), Ln*(1-t), Ln*(1-t))
                 S('C+20 L+20',        Cn*(1+t), Ln*(1+t), Ln*(1+t))
                 S('L1+20 L2-20',      Cn,       Ln*(1+t), Ln*(1-t))
                 S('L1-20 L2+20',      Cn,       Ln*(1-t), Ln*(1+t)) ];
        if cfg.loadStep.enabled
            ls = S('Load step', Cn, Ln, Ln);
            ls.Vin0 = n.Vin1; ls.Vin1 = n.Vin1;            % constant 250 V
            if isfield(cfg.loadStep,'R0'), ls.R0 = cfg.loadStep.R0; end
            ls.R1 = cfg.loadStep.R1; ls.t_load = cfg.loadStep.t;
            ls.t_event = cfg.loadStep.t;
            scen = [scen; ls];
        end
    otherwise
        error('Unknown scenario set "%s".', set);
end
end
