function [xBest, fBest, curve, info] = de(fobj, lb, ub, nPop, maxEval, opt)
%DE  Differential Evolution, DE/rand/1/bin (Storn & Price, J. Glob. Optim. 1997).
%
%   [xBest,fBest,curve,info] = de(fobj, lb, ub, nPop, maxEval, opt)
%   minimises fobj(x) over lb <= x <= ub with at most maxEval evaluations
%   (same budget as RCO for a fair comparison).
%
%   For each target vector x_i:
%     mutant   v = x_r1 + F * (x_r2 - x_r3),   r1 ~= r2 ~= r3 ~= i
%     crossover u_j = v_j if rand < CR or j = jrand, else x_ij
%     bounds   components outside [lb,ub] are reset between x_ij and the bound
%     selection x_i <- u if f(u) <= f(x_i)
%
%   opt fields (optional): F (0.5), CR (0.9), seed, verbose
%   Outputs as in rco.m: curve = best f after each generation (first entry =
%   initial population), info.nEval, info.log = [eval gen x f] per evaluation.

if nargin < 6, opt = struct(); end
d  = numel(lb); lb = lb(:).'; ub = ub(:).';
Fm = getopt(opt, 'F', 0.5);
CR = getopt(opt, 'CR', 0.9);
vb = getopt(opt, 'verbose', true);
if isfield(opt,'seed'), rng(opt.seed); end

nEval = 0; logE = zeros(0, d+3);

X = lb + rand(nPop, d) .* (ub - lb);
Fx = zeros(nPop,1);
for i = 1:nPop, Fx(i) = ev(X(i,:), 0); end
[fBest, ib] = min(Fx); xBest = X(ib,:);
curve = fBest; g = 0;
if vb, fprintf('DE  gen %2d  best %.6g  evals %d\n', g, fBest, nEval); end

while nEval < maxEval
    g = g + 1;
    for i = 1:nPop
        if nEval >= maxEval, break; end
        r = randperm(nPop - 1, 3); r(r >= i) = r(r >= i) + 1;   % three indices ~= i
        v = X(r(1),:) + Fm * (X(r(2),:) - X(r(3),:));
        jr = randi(d);
        mask = rand(1,d) < CR; mask(jr) = true;
        u = X(i,:); u(mask) = v(mask);
        lo = u < lb; hi = u > ub;                 % bounce-back between parent and bound
        u(lo) = lb(lo) + rand(1,nnz(lo)) .* (X(i,lo) - lb(lo));
        u(hi) = ub(hi) - rand(1,nnz(hi)) .* (ub(hi) - X(i,hi));
        fu = ev(u, g);
        if fu <= Fx(i)
            X(i,:) = u; Fx(i) = fu;
            if fu < fBest, fBest = fu; xBest = u; end
        end
    end
    curve(end+1,1) = fBest; %#ok<AGROW>
    if vb, fprintf('DE  gen %2d  best %.6g  evals %d\n', g, fBest, nEval); end
end
info.nEval = nEval; info.log = logE; info.nGen = g;

    function f = ev(x, it)
        f = fobj(x); nEval = nEval + 1;
        logE(end+1,:) = [nEval it x f]; %#ok<AGROW>
    end
end

function v = getopt(s, f, d)
if isfield(s, f), v = s.(f); else, v = d; end
end
