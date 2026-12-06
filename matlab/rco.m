function [xBest, fBest, curve, info] = rco(fobj, lb, ub, nPop, maxIt, opt)
%RCO  Red-Crowned Crane Optimization (Kang & Ma, Biomimetics 10(9):565, 2025).
%
%   [xBest,fBest,curve,info] = rco(fobj, lb, ub, nPop, maxIt, opt)
%   minimises fobj(x) over lb <= x <= ub.
%
%   Each iteration t = 1..T:
%   1) Dispersing for foraging (cranes sorted by fitness)
%      - top k cranes, random foragers        (Eq. 6)
%          X' = X + c1 * R .* (Xhome - X),            c1 = 2, R ~ U(0,1)^d
%      - remaining cranes, long-distance foragers
%          if cr < sqrt(t/T)  -> escaping from danger (Eq. 8)
%              X' = X + r1*rand.*(Xrand - X) + r2*rand.*(Xpbest - X),  r1,r2 ~ U(1,2)
%          else                                   (Eq. 7)
%              X' = X + c2 * (Xhome - X),            c2 = 5 - 4 t/T
%   2) Gathering for roosting                  (Eq. 9)
%          X  = X' + c3 * r3 * (Xhome0 - X'),        c3 = 2 - t/T, r3 ~ U(0,1)
%      Xhome0 = best position after foraging (updated only if better)
%   3) Dancing: with probability pDance a crane moves toward the best
%      (X_first) or second-best (X_second) crane  (Eqs. 10-11)
%          X' = X + u * r4 .* (X_pair - X),           r4 ~ U(0,1)^d
%      and keeps the move only if it improves its fitness.
%
%   NOTE: the exact form of Eq. 8 and of the dance trigger/coefficient u
%   are implemented as read from the paper's description; if you already
%   have an RCO implementation for Paper 2, check these lines against it.
%
%   opt fields: k, pDance, u, seed, verbose (all optional)
%   info: nEval, log (every evaluation: [eval iter x f]), pbest, history

if nargin < 6, opt = struct(); end
d  = numel(lb); lb = lb(:).'; ub = ub(:).';
k  = getopt(opt, 'k', round(nPop/2));
pD = getopt(opt, 'pDance', 0.5);
u  = getopt(opt, 'u', 1);
vb = getopt(opt, 'verbose', true);
if isfield(opt,'seed'), rng(opt.seed); end

nEval = 0; logE = zeros(0, d+3);
clip  = @(X) min(max(X, lb), ub);

% ---- initialisation (Eqs. 1-3) ----
X = lb + rand(nPop, d) .* (ub - lb);
F = evalPop(X, 0);
Pb = X; Fp = F;
[fBest, ib] = min(F); xBest = X(ib,:);
curve = zeros(maxIt+1, 1); curve(1) = fBest;
if vb, fprintf('RCO it %2d  best %.6g  evals %d\n', 0, fBest, nEval); end

for t = 1:maxIt
    c1 = 2; c2 = 5 - 4*t/maxIt; c3 = 2 - t/maxIt;
    Xhome = xBest;

    % ---- 1) dispersing for foraging ----
    [~, ord] = sort(F);
    Xn = X;
    for r = 1:nPop
        i = ord(r);
        if r <= k                                     % random forager
            Xn(i,:) = X(i,:) + c1 * rand(1,d) .* (Xhome - X(i,:));
        else                                          % long-distance forager
            cr = rand;
            if cr < sqrt(t/maxIt)                     % escaping from danger
                Xr = lb + rand(1,d) .* (ub - lb);
                r1 = 1 + rand; r2 = 1 + rand;
                Xn(i,:) = X(i,:) + r1*rand(1,d).*(Xr - X(i,:)) ...
                                 + r2*rand(1,d).*(Pb(i,:) - X(i,:));
            else
                Xn(i,:) = X(i,:) + c2 * (Xhome - X(i,:));
            end
        end
    end
    Xn = clip(Xn);
    Fn = evalPop(Xn, t);
    [Pb, Fp] = upd_pbest(Pb, Fp, Xn, Fn);
    [fBest, xBest] = upd_gbest(fBest, xBest, Xn, Fn);

    % ---- 2) gathering for roosting ----
    Xhome0 = xBest;                                   % only changes if improved
    X = clip(Xn + c3 * rand(nPop,1) .* (Xhome0 - Xn));
    F = evalPop(X, t);
    [Pb, Fp] = upd_pbest(Pb, Fp, X, F);
    [fBest, xBest] = upd_gbest(fBest, xBest, X, F);

    % ---- 3) dancing (pair = best and second-best cranes) ----
    [~, ord] = sort(F);
    Xf = X(ord(1),:); Xs = X(ord(min(2,nPop)),:);
    idx = find(rand(nPop,1) < pD);
    idx = setdiff(idx, ord(1));                       % the leader does not move
    if ~isempty(idx)
        Xd = X(idx,:);
        for j = 1:numel(idx)
            if rand < 0.5, Xp = Xf; else, Xp = Xs; end
            Xd(j,:) = X(idx(j),:) + u * rand(1,d) .* (Xp - X(idx(j),:));
        end
        Xd = clip(Xd);
        Fd = evalPop(Xd, t);
        better = Fd < F(idx);
        X(idx(better),:) = Xd(better,:); F(idx(better)) = Fd(better);
        [Pb, Fp] = upd_pbest(Pb, Fp, Xd, Fd, idx);
        [fBest, xBest] = upd_gbest(fBest, xBest, Xd, Fd);
    end

    curve(t+1) = fBest;
    if vb, fprintf('RCO it %2d  best %.6g  evals %d\n', t, fBest, nEval); end
end

info.nEval = nEval;
info.log   = logE;           % columns: eval, iter, x(1..d), f
info.pbest = Pb; info.fpbest = Fp;

% ---------------- nested helpers ----------------
    function Fv = evalPop(P, it)
        Fv = zeros(size(P,1),1);
        for q = 1:size(P,1)
            Fv(q) = fobj(P(q,:));
            nEval = nEval + 1;
            logE(end+1,:) = [nEval it P(q,:) Fv(q)]; %#ok<AGROW>
        end
    end
end

function [Pb, Fp] = upd_pbest(Pb, Fp, X, F, idx)
if nargin < 5, idx = (1:size(X,1)).'; end
for j = 1:numel(idx)
    if F(j) < Fp(idx(j)), Pb(idx(j),:) = X(j,:); Fp(idx(j)) = F(j); end
end
end

function [fB, xB] = upd_gbest(fB, xB, X, F)
[fm, im] = min(F);
if fm < fB, fB = fm; xB = X(im,:); end
end

function v = getopt(s, f, d)
if isfield(s, f), v = s.(f); else, v = d; end
end
