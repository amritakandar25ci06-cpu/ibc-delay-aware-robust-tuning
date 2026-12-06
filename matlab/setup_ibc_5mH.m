function setup_ibc_5mH()
%SETUP_IBC_5MH  Build ibc_5mH.slx and check it.
%
%   1) builds the model (BUILD_IBC_5MH);
%   2) gates OFF, 20 ms: the output must charge to about Vin through the
%      diodes. A short-circuit current or a dead output means a source or
%      MOSFET terminal is reversed -> the model is rebuilt with that block
%      swapped (up to 3 attempts);
%   3) sets the sign of every meter (sgn_* gains) so that Vin, Vout, IL1 and
%      IL2 are positive;
%   4) closed loop, 120 ms, bring-up gains: Vout must reach 400 V (+/-2 %)
%      with equal phase currents. Prints PASS / FAIL.
tries = [0 0; 1 0; 0 1; 1 1];        % [swapFet swapSrc]
ok = false;
for k = 1:size(tries,1)
    opt = struct('swapFet', logical(tries(k,1)), 'swapSrc', logical(tries(k,2)));
    mdl = build_ibc_5mH(opt);
    v = ibc_5mH_defaults(true);
    r = runtest(mdl, 0, 0.02);
    vo = mean(abs(r.Vout)); il = max(abs([r.IL1; r.IL2]));
    fprintf('  gates off: |Vout| = %.1f V, max |IL| = %.1f A\n', vo, il);
    if il < 20 && vo > 0.8*v.Vin0, ok = true; break; end
    fprintf('  -> orientation wrong, rebuilding with another terminal order\n');
end
if ~ok, error('Self-test failed in all orientations - send the printed output.'); end

% meter signs
sgnSet(mdl, 'Vin',  mean(r.Vin));
sgnSet(mdl, 'Vout', mean(r.Vout));
sgnSet(mdl, 'IL1',  mean(r.IL1));
sgnSet(mdl, 'IL2',  mean(r.IL2));
save_system(mdl);

% closed loop
r = runtest(mdl, 1, 0.12);
w = r.t > 0.1;
Vo = mean(r.Vout(w)); I1 = mean(r.IL1(w)); I2 = mean(r.IL2(w));
fprintf('  closed loop: Vout = %.1f V, IL1 = %.3f A, IL2 = %.3f A\n', Vo, I1, I2);
if abs(Vo - 400) < 8 && abs(I1 - I2) < 0.1*max(I1,I2) && I1 > 2
    fprintf('PASS - ibc_5mH.slx is ready.\n');
else
    fprintf(2, 'FAIL - send this output and a screenshot of the Vout scope.\n');
end
end

function r = runtest(mdl, en, T)
in = Simulink.SimulationInput(mdl);
in = in.setVariable('pwm_en', en);
in = in.setModelParameter('StopTime', num2str(T));
o = sim(in);
[r.t, r.Vout] = gs(o, 'Vout');
[~, r.Vin]  = gs(o, 'Vin');
[~, r.IL1]  = gs(o, 'IL1');
[~, r.IL2]  = gs(o, 'IL2');
w = r.t > T/2;                          % second half only
f = fieldnames(r);
for k = 1:numel(f), r.(f{k}) = r.(f{k})(w); end
end

function [t, y] = gs(o, n)
v = o.get(n); t = v.Time; y = squeeze(v.Data);
end

function sgnSet(mdl, nm, val)
if val < 0
    b = [mdl '/sgn_' nm];
    set_param(b, 'Gain', num2str(-str2double(get_param(b, 'Gain'))));
    fprintf('  %s meter sign reversed\n', nm);
end
end
