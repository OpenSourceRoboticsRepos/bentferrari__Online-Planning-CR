function d = ocr_clear(P, obs, r)
% Minimum clearance (distance to circle surface, radius r) of points P to circular obstacles obs (n x 2).
  d = Inf;
  for o = 1:size(obs, 1)
    d = min(d, min(sqrt(sum((P - obs(o, :)) .^ 2, 2))) - r);
  end
end
