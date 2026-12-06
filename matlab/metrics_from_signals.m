function m = metrics_from_signals(t, v, i1, i2, ok, sc, cfg)
%METRICS_FROM_SIGNALS  Metrics on a uniform time grid.
%
% Start-up (0 .. t_event):  overshoot, undershoot, rise (10-90 %), settling (2 %)
% Event (t_event .. +evWin): dip, peak, max deviation, recovery time (1 % band)
% Steady windows of length Tw:  'pre' = just before the event (180 V / full load)
%                               'post'= end of simulation  (250 V / after load step)
%   Vmean, Vpp, Vrms(ac), I1/I2 mean and p-p, mismatch M = |I1-I2|/mean*100
% Whole run: ITAE = int t*|Vref - v| dt
Vref = cfg.Vref;
f = {'ITAE','os_pct','us_pct','tr_ms','ts_ms','dip_V','peak_V','dev_V','dev_pct','rec_ms', ...
     'Vmean_pre','Vpp_pre','Vrms_pre','I1_pre','I2_pre','I1pp_pre','I2pp_pre','M_pre', ...
     'Vmean_post','Vpp_post','Vrms_post','I1_post','I2_post','I1pp_post','I2pp_post','M_post', ...
     'err_pct'};
m = cell2struct(num2cell(nan(numel(f),1)), f, 1);
m.ok = false;
if isempty(ok) || ~ok || any(~isfinite(v)), return; end

t0 = 0; if isfield(cfg.met,'tStart'), t0 = cfg.met.tStart; end
w0 = t >= t0;                                   % from the start command on
e  = Vref - v;
m.ITAE = trapz(t(w0), (t(w0) - t0) .* abs(e(w0)));

te = min(sc.t_event, t(end));
% ---- start-up ----
su = t >= t0 & t < te;
if any(su)
    vs = v(su); ts = t(su);
    [vmax, kpk] = max(vs);
    m.os_pct = max(0, (vmax - Vref)/Vref*100);
    v0 = vs(1);
    k10 = find(vs >= v0 + 0.1*(Vref - v0), 1);
    k90 = find(vs >= v0 + 0.9*(Vref - v0), 1);
    if ~isempty(k10) && ~isempty(k90), m.tr_ms = (ts(k90) - ts(k10))*1e3; end
    kus = ts >= ts(kpk) & ts <= ts(kpk) + 0.02;
    m.us_pct = max(0, (Vref - min(vs(kus)))/Vref*100);
    kout = find(abs(vs - Vref) > cfg.met.setBand*Vref, 1, 'last');
    if isempty(kout), m.ts_ms = 0; else, m.ts_ms = (ts(min(kout+1, numel(ts))) - t0)*1e3; end
end
% ---- event ----
ew = t >= te & t <= min(te + cfg.met.evWin, t(end));
if any(ew) && sc.t_event < t(end)
    ve = v(ew); tw = t(ew);
    m.dip_V  = max(0, Vref - min(ve));
    m.peak_V = max(0, max(ve) - Vref);
    m.dev_V  = max(m.dip_V, m.peak_V);
    m.dev_pct= m.dev_V/Vref*100;
    kout = find(abs(ve - Vref) > cfg.met.recBand*Vref, 1, 'last');
    if isempty(kout), m.rec_ms = 0; else, m.rec_ms = (tw(kout) - te)*1e3; end
else
    m.dip_V = 0; m.peak_V = 0; m.dev_V = 0; m.dev_pct = 0; m.rec_ms = 0;
end
% ---- steady windows ----
Tw = cfg.met.Tw;
wp = t >= te - Tw & t < te;
wq = t >= t(end) - Tw;
m = win(m, 'pre',  v(wp), i1(wp), i2(wp));
m = win(m, 'post', v(wq), i1(wq), i2(wq));
m.err_pct = abs(Vref - m.Vmean_post)/Vref*100;

m.ok = isfinite(m.Vmean_post) && m.err_pct < 5 && m.Vpp_post < 0.1*Vref;
end

function m = win(m, tag, v, i1, i2)
if isempty(v), return; end
m.(['Vmean_' tag]) = mean(v);
m.(['Vpp_'   tag]) = max(v) - min(v);
m.(['Vrms_'  tag]) = sqrt(mean((v - mean(v)).^2));
m.(['I1_'    tag]) = mean(i1);
m.(['I2_'    tag]) = mean(i2);
m.(['I1pp_'  tag]) = max(i1) - min(i1);
m.(['I2pp_'  tag]) = max(i2) - min(i2);
m.(['M_'     tag]) = abs(mean(i1) - mean(i2)) / ((mean(i1) + mean(i2))/2) * 100;
end
