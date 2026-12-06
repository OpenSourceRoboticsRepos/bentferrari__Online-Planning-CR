function [x, fval, exitflag, output, lambda, grad, hessian] = fmincon(fun, x0, A, b, Aeq, beq, lb, ub, nonlcon, options)
% Minimal substitute for MATLAB Optimization Toolbox fmincon() (replication shim), mapped onto
% Octave's built-in SQP solver sqp() (BFGS-SQP, finite-difference gradients).
% Supports bounds and nonlinear constraints c(x)<=0, ceq(x)=0; linear constraints via -A*x+b>=0.
  if nargin < 9, nonlcon = []; end
  sz = size(x0); x0 = x0(:);
  if nargin < 7 || isempty(lb), lb = -Inf(size(x0)); end
  if nargin < 8 || isempty(ub), ub = Inf(size(x0)); end
  phi = @(xx) fun(reshape(xx, sz));
  neq = 0;
  if ~isempty(nonlcon), [~, ceq0] = nonlcon(reshape(x0, sz)); neq = numel(ceq0); end
  hfun = @(xx) ineq(xx);
  if neq > 0, gfun = @(xx) eqc(xx); else, gfun = []; end
  t0 = tic;
  [xs, obj, info, iter, nf, lam] = sqp(x0, phi, gfun, hfun, lb(:), ub(:), 400, 1e-8);
  t = toc(t0);
  x = reshape(xs, sz); fval = obj;
  switch info
    case 101, exitflag = 1;
    case 104, exitflag = 2;
    case 103, exitflag = 0;
    otherwise, exitflag = -2;
  end
  maxc = 0;
  if ~isempty(nonlcon), [cc, ce] = nonlcon(x); maxc = max([0; cc(:); abs(ce(:))]); end
  if ~isempty(A), maxc = max(maxc, max(A * xs - b(:))); end
  output = struct('iterations', iter, 'funcCount', nf, 'sqpinfo', info, 'constrviolation', maxc, 'time', t);
  lambda = lam; grad = []; hessian = [];
  global OCR_SHIMLOG
  OCR_SHIMLOG(end+1).solver = 'fmincon';
  OCR_SHIMLOG(end).x = x; OCR_SHIMLOG(end).fval = fval; OCR_SHIMLOG(end).maxc = maxc;
  OCR_SHIMLOG(end).time = t; OCR_SHIMLOG(end).exitflag = exitflag; OCR_SHIMLOG(end).nev = nf;

  function h = ineq(xx)
    h = [];
    if ~isempty(nonlcon), [cc, ~] = nonlcon(reshape(xx, sz)); h = -cc(:); end
    if ~isempty(A), h = [h; b(:) - A * xx]; end
    if isempty(h), h = 1; end
  end
  function g = eqc(xx)
    [~, ce] = nonlcon(reshape(xx, sz)); g = ce(:);
  end
end
