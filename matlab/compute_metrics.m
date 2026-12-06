function m = compute_metrics(out, sc, cfg)
%COMPUTE_METRICS  Performance metrics of one simulation (see metrics_from_signals).
if isempty(out)
    m = metrics_from_signals([], [], [], [], [], sc, cfg); return;
end
[tv, v ] = get_signal(out, cfg.sig.Vout);
[t1, i1] = get_signal(out, cfg.sig.IL1);
[t2, i2] = get_signal(out, cfg.sig.IL2);
% common uniform grid
t  = (0:cfg.met.dt:cfg.Tstop).';
v  = resample_u(tv, v,  t);
i1 = resample_u(t1, i1, t);
i2 = resample_u(t2, i2, t);
m = metrics_from_signals(t, v, i1, i2, true, sc, cfg);
end

function yq = resample_u(t, y, tq)
t = t(:); y = y(:);
k = isfinite(t) & isfinite(y); t = t(k); y = y(k);
if numel(t) < 2, error('ibc:badsignal', 'signal too short or not finite'); end
[t, ia] = unique(t, 'last');
yq = interp1(t, y(ia), tq, 'linear', 'extrap');
end
