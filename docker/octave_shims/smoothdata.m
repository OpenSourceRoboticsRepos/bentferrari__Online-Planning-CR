function B = smoothdata(A, method, w)
% Minimal substitute for MATLAB smoothdata(A,'gaussian',w) along dim 1 (replication shim).
% Gaussian-weighted moving average; window of w samples (even w: w/2 before, w/2-1 after the
% sample, as in MATLAB), std = w/5, truncated and renormalised at the ends ('shrink').
  if ~strcmpi(method, 'gaussian'), error('smoothdata shim: only ''gaussian'' supported'); end
  rowvec = isrow(A); if rowvec, A = A(:); end
  n = size(A, 1); before = floor(w / 2); after = ceil(w / 2) - 1;
  sigma = w / 5; B = zeros(size(A));
  for r = 1:n
    idx = max(1, r - before):min(n, r + after);
    wt = exp(-0.5 * ((idx - r) / sigma) .^ 2); wt = wt / sum(wt);
    B(r, :) = wt * A(idx, :);
  end
  if rowvec, B = B.'; end
end
