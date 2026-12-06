function [Lo, Li1, Li2, Tcl, op] = ibc_loops(g, Vin, C, L1, L2, R, cfg)
%IBC_LOOPS  Discrete small-signal model of interleavedfinal_PI with its
%cascaded PI controller (Control System Toolbox).
%
%   Plant: averaged CCM model with the parasitics of the Simulink model
%     L1 diL1/dt = Vin - (rL1 + d1 Rsw + (1-d1) Rd) iL1 - (1-d1)(vo + Vf)
%     L2 diL2/dt = Vin - (rL2 + d2 Rsw + (1-d2) Rd) iL2 - (1-d2)(vo + Vf)
%     C  dvC/dt  = iD - vo/R,   iD = (1-d1) iL1 + (1-d2) iL2
%     vo = (vC + rC iD)/(1 + rC/R)                    (capacitor ESR)
%   linearised numerically at vo = Vref, iL1 = iL2 (both current loops share
%   the same reference), then discretised with ZOH at Ts = 50 us.
%   Controllers: discrete parallel PI, forward Euler,  C(z) = Kp + Ki Ts/(z-1),
%   exactly as the three PID blocks. Outer output = reference of each phase.
%   cfg.ss.extraDelay adds z^-n on both duty commands (computation delay).
%
%   Lo  : outer voltage-loop gain, inner loops closed (broken at iref)
%   Li1 : phase-1 current-loop gain, all other loops closed (broken at d1)
%   Li2 : phase-2 current-loop gain
%   Tcl : closed loop vref -> vo
%   op  : operating point (duties, phase current, headroom to the 3 A clamp)
p = cfg.par; Ts = cfg.Ts_ctrl; Vo = cfg.Vref;

    function [dx, y] = f(x, u)
        i1 = x(1); i2 = x(2); vc = x(3); a = u(1); b = u(2);
        iD = (1-a)*i1 + (1-b)*i2;
        vo = (vc + p.rC*iD)/(1 + p.rC/R);
        dx = [(Vin - (p.rL1 + a*p.Rsw + (1-a)*p.Rd)*i1 - (1-a)*(vo + p.Vf))/L1
              (Vin - (p.rL2 + b*p.Rsw + (1-b)*p.Rd)*i2 - (1-b)*(vo + p.Vf))/L2
              (iD - vo/R)/C];
        y = [i1; i2; vo];
    end

% ---- operating point: unknowns d1, d2, I (vo = Vref, iC = 0 -> vC = Vref)
F = @(z) [Vin - (p.rL1 + z(1)*p.Rsw + (1-z(1))*p.Rd)*z(3) - (1-z(1))*(Vo + p.Vf)
          Vin - (p.rL2 + z(2)*p.Rsw + (1-z(2))*p.Rd)*z(3) - (1-z(2))*(Vo + p.Vf)
          (2 - z(1) - z(2))*z(3) - Vo/R];
z = [1 - Vin/Vo; 1 - Vin/Vo; Vo^2/(R*Vin)/2];
for it = 1:50
    r = F(z); J = zeros(3);
    for k = 1:3, e = zeros(3,1); e(k) = 1e-7; J(:,k) = (F(z+e) - r)/1e-7; end
    z = z - J\r;
    if norm(r) < 1e-10, break; end
end
x0 = [z(3); z(3); Vo]; u0 = [z(1); z(2)];

% ---- numerical Jacobians
A = zeros(3); B = zeros(3,2); Cm = zeros(3); D = zeros(3,2); h = 1e-6;
for k = 1:3
    e = zeros(3,1); e(k) = h;
    [fp, yp] = f(x0+e, u0); [fm, ym] = f(x0-e, u0);
    A(:,k) = (fp - fm)/(2*h); Cm(:,k) = (yp - ym)/(2*h);
end
for k = 1:2
    e = zeros(2,1); e(k) = h;
    [fp, yp] = f(x0, u0+e); [fm, ym] = f(x0, u0-e);
    B(:,k) = (fp - fm)/(2*h); D(:,k) = (yp - ym)/(2*h);
end
G = c2d(ss(A, B, Cm, D), Ts, 'zoh');
nd = cfg.ss.extraDelay;
if nd > 0
    zd = tf(1, [1 zeros(1, nd)], Ts);
    G = G * append(zd, zd);
end
G.InputName = {'d1','d2'}; G.OutputName = {'iL1','iL2','vo'};

PI = @(Kp, Ki) pid(Kp, Ki, 0, 0, Ts, 'IFormula', 'ForwardEuler');
Cv  = PI(g.Kpv,  g.Kiv);  Cv.InputName  = 'ev';  Cv.OutputName  = 'iref';
Ci1 = PI(g.Kpi1, g.Kii1); Ci1.InputName = 'ei1'; Ci1.OutputName = 'd1';
Ci2 = PI(g.Kpi2, g.Kii2); Ci2.InputName = 'ei2'; Ci2.OutputName = 'd2';
ks  = 1; if strcmp(cfg.ss.irefMode, 'total'), ks = 0.5; end
K   = ss([ks; ks], 'Ts', Ts); K.InputName = 'iref'; K.OutputName = {'ir1','ir2'};
S1 = sumblk('ev = vref - vo');
S2 = sumblk('ei1 = ir1 - iL1');
S3 = sumblk('ei2 = ir2 - iL2');

T   = connect(G, Cv, Ci1, Ci2, K, S1, S2, S3, 'vref', 'vo', {'iref','d1','d2'});
Lo  = getLoopTransfer(T, 'iref', -1);
Li1 = getLoopTransfer(T, 'd1',   -1);
Li2 = getLoopTransfer(T, 'd2',   -1);
Tcl = getIOTransfer(T, 'vref', 'vo');

Leq = 1/(1/L1 + 1/L2); Dp = 1 - mean(u0);
op = struct('Vin',Vin,'d1',u0(1),'d2',u0(2),'I_phase',z(3), ...
    'Iref_headroom_pct', (p.IrefMax - z(3))/p.IrefMax*100, ...
    'f_rhpz_Hz', R*Dp^2/(2*pi*Leq), 'rho', max(abs(pole(Tcl))));
end
