function [pmMin, stable] = pm_worst(x, cfg, scen, nDelay)
%PM_WORST  Smallest phase margin (deg) of the outer and both inner loops over
%   all scenarios at the initial and final input voltage, on the discrete
%   model with an nDelay-sample computational delay (same loop as fitness_robust).
if nargin < 4, nDelay = cfg.fit.pmDelay; end
g = expand_gains(x, cfg);
c2 = cfg; c2.ss.extraDelay = nDelay;
pmMin = inf; stable = true;
for s = 1:numel(scen)
    for v = [scen(s).Vin0 scen(s).Vin1]
        [Lo, Li1, Li2, Tcl] = ibc_loops(g, v, scen(s).C, scen(s).L1, scen(s).L2, scen(s).R0, c2);
        if ~isstable(Tcl), stable = false; pmMin = -inf; return; end
        [~, p0] = margin(Lo); [~, p1] = margin(Li1); [~, p2] = margin(Li2);
        pmMin = min([pmMin p0 p1 p2]);
    end
end
end
