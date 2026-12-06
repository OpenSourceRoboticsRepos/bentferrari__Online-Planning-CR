function [dmin, dlist] = ocr_insertion_clearance(raw)
% Replays plot_insertion.m (flip + smoothdata gaussian 20, steps 10..150) and returns the
% min clearance to its three r=2 circular obstacles.
  obs = [-2 15; 5 22; 8 10]; x = smoothdata(flip(raw) / 10, 'gaussian', 20);
  dlist = zeros(141, 1);
  for i = 10:150
    dlist(i - 9) = ocr_clear(ocr_points(x(i, :), -30 + 0.2 * i), obs, 2);
  end
  dmin = min(dlist);
end
