function [x, fval, exitflag, output, population, scores] = ga(fun, nvars, A, b, Aeq, beq, lb, ub, nonlcon, options)
% Minimal open substitute for MATLAB Global Optimization Toolbox ga() (replication shim).
% Real-coded GA: population DEMO_GA_POP (default 50), elite 5%, binary tournament selection,
% scattered crossover (fraction 0.8), Gaussian mutation shrinking over generations, clipped to
% [lb,ub]. Nonlinear constraints c(x)<=0 handled by Deb's feasibility rules (feasible beats
% infeasible; infeasible ranked by total violation) instead of MATLAB's augmented-Lagrangian GA.
% Stops after DEMO_GA_GENS generations (default 60) or 20 stall generations. A, b, Aeq, beq unsupported.
  if nargin < 9, nonlcon = []; end
  if (nargin >= 3 && ~isempty(A)) || (nargin >= 5 && ~isempty(Aeq))
    error('ga shim: linear constraints not supported');
  end
  P = envnum('DEMO_GA_POP', 50); G = envnum('DEMO_GA_GENS', 60); stallG = 20;
  lb = lb(:).'; ub = ub(:).'; span = ub - lb;
  nel = max(1, ceil(0.05 * P));
  t0 = tic; nev = 0;
  pop = lb + rand(P, nvars) .* span;
  [f, v] = evalpop(pop);
  best_hist = []; gen = 0;
  for gen = 1:G
    [~, ord] = rankpop(f, v);
    elite = pop(ord(1:nel), :);
    nkids = P - nel; kids = zeros(nkids, nvars);
    sigma = 0.25 * span * (1 - gen / G) + 1e-3 * span;
    for c = 1:nkids
      p1 = pop(tourn(f, v), :); p2 = pop(tourn(f, v), :);
      if rand < 0.8
        m = rand(1, nvars) < 0.5; ch = p1; ch(m) = p2(m);
      else
        ch = p1;
      end
      if rand < 0.2 || isequal(ch, p1)
        ch = ch + sigma .* randn(1, nvars);
      end
      kids(c, :) = min(max(ch, lb), ub);
    end
    [fk, vk] = evalpop(kids);
    pop = [elite; kids]; f = [f(ord(1:nel)); fk]; v = [v(ord(1:nel)); vk];
    [~, ord] = rankpop(f, v);
    best_hist(end+1) = f(ord(1)) + 1e6 * v(ord(1));
    if gen > stallG && abs(best_hist(end - stallG) - best_hist(end)) <= 1e-6 * max(1, abs(best_hist(end)))
      break;
    end
  end
  [~, ord] = rankpop(f, v);
  x = pop(ord(1), :); fval = f(ord(1));
  exitflag = 1; if v(ord(1)) > 1e-6, exitflag = -2; elseif gen == G, exitflag = 0; end
  population = pop; scores = f;
  output = struct('generations', gen, 'funccount', nev, 'maxconstraint', v(ord(1)), 'time', toc(t0));
  global OCR_SHIMLOG
  OCR_SHIMLOG(end+1).solver = 'ga';
  OCR_SHIMLOG(end).x = x; OCR_SHIMLOG(end).fval = fval; OCR_SHIMLOG(end).maxc = v(ord(1));
  OCR_SHIMLOG(end).time = output.time; OCR_SHIMLOG(end).exitflag = exitflag; OCR_SHIMLOG(end).nev = nev;

  function [ff, vv] = evalpop(X)
    n = size(X, 1); ff = zeros(n, 1); vv = zeros(n, 1);
    for r = 1:n
      ff(r) = fun(X(r, :));
      if ~isempty(nonlcon)
        [cc, ceq] = nonlcon(X(r, :));
        vv(r) = sum(max(cc(:), 0)) + sum(abs(ceq(:)));
      end
    end
    nev = nev + n;
  end
  function k = tourn(ff, vv)
    a = randi(numel(ff)); b2 = randi(numel(ff));
    if better(ff(a), vv(a), ff(b2), vv(b2)), k = a; else, k = b2; end
  end
end
function t = better(fa, va, fb, vb)
  if va <= 0 && vb <= 0, t = fa <= fb; else, t = va <= vb; end
end
function [s, ord] = rankpop(f, v)
  key = f; key(v > 0) = 1e12 + v(v > 0);   % feasible first, then by violation
  [s, ord] = sort(key);
end
function v = envnum(name, def)
  s = getenv(name); if isempty(s), v = def; else, v = str2double(s); end
end
