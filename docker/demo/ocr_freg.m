function f = ocr_freg(theta, target)
% Regular part of final_shape_fun.m: |tip - target| + |theta(1:3)| (without the 1e-5/prod(theta) term).
  [~, ~, ~, tip] = construct_tdcr_cc([theta(1:3) / 10; 10 10 10], theta(4));
  f = norm(tip - target) + norm(theta(1:3));
end
