function g = expand_gains(x, cfg)
%EXPAND_GAINS  Map the optimisation vector x to the six controller gains.
g = cfg.conv;
switch cfg.tune.mode
    case 'all4'
        g.Kpv = x(1); g.Kiv = x(2);
        g.Kpi1 = x(3); g.Kii1 = x(4); g.Kpi2 = x(3); g.Kii2 = x(4);
    case 'all6'
        g.Kpv = x(1); g.Kiv = x(2);
        g.Kpi1 = x(3); g.Kii1 = x(4); g.Kpi2 = x(5); g.Kii2 = x(6);
    case 'outer'
        g.Kpv = x(1); g.Kiv = x(2);
    otherwise
        error('Unknown tune.mode "%s".', cfg.tune.mode);
end
end
