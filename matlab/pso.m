function [xBest, fBest, curve, info] = pso(fobj, lb, ub, nPop, maxEval, opt)
%PSO  Particle swarm optimisation with constriction coefficients
%     (Kennedy & Eberhart 1995; Clerc & Kennedy 2002: w = 0.7298, c1 = c2 = 1.49618).
%
%   [xBest,fBest,curve,info] = pso(fobj, lb, ub, nPop, maxEval, opt)
%   Same interface and evaluation budget as de.m / rco.m.
%   Velocities are limited to vmaxFrac*(ub-lb); positions are clipped to the
%   bounds and the velocity component is set to zero at a bound.
%
%   opt fields (optional): w, c1, c2, vmaxFrac (0.2), seed, verbose

if nargin < 6, opt = struct(); end
d  = numel(lb); lb = lb(:).'; ub = ub(:).';
w  = getopt(opt, 'w', 0.7298);
c1 = getopt(opt, 'c1', 1.49618);
c2 = getopt(opt, 'c2', 1.49618);
vmax = getopt(opt, 'vmaxFrac', 0.2) * (ub - lb);
vb = getopt(opt, 'verbose', true);
if isfield(opt,'seed'), rng(opt.seed); end

nEval = 0; logE = zeros(0, d+3);

X = lb + rand(nPop, d) .* (ub - lb);
V = (2*rand(nPop, d) - 1) .* vmax;
Fx = zeros(nPop,1);
for i = 1:nPop, Fx(i) = ev(X(i,:), 0); end
P = X; Fp = Fx;
[fBest, ib] = min(Fp); xBest = P(ib,:);
curve = fBest; t = 0;
if vb, fprintf('PSO it %2d  best %.6g  evals %d\n', t, fBest, nEval); end

while nEval < maxEval
    t = t + 1;
    for i = 1:nPop
        if nEval >= maxEval, break; end
        V(i,:) = w*V(i,:) + c1*rand(1,d).*(P(i,:) - X(i,:)) + c2*rand(1,d).*(xBest - X(i,:));
        V(i,:) = max(min(V(i,:), vmax), -vmax);
        X(i,:) = X(i,:) + V(i,:);
        out = X(i,:) < lb | X(i,:) > ub;
        X(i,:) = min(max(X(i,:), lb), ub); V(i,out) = 0;
        f = ev(X(i,:), t);
        if f < Fp(i), P(i,:) = X(i,:); Fp(i) = f; end
        if f < fBest, fBest = f; xBest = X(i,:); end
    end
    curve(end+1,1) = fBest; %#ok<AGROW>
    if vb, fprintf('PSO it %2d  best %.6g  evals %d\n', t, fBest, nEval); end
end
info.nEval = nEval; info.log = logE; info.nIter = t;

    function f = ev(x, it)
        f = fobj(x); nEval = nEval + 1;
        logE(end+1,:) = [nEval it x f]; %#ok<AGROW>
    end
end

function v = getopt(s, f, d)
if isfield(s, f), v = s.(f); else, v = d; end
end
