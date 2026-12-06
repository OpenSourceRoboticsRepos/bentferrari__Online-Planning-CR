function P = ocr_points(k, z)
% 150x2 backbone points of the 3-section robot (curvatures k = theta/l, l = 10) via upstream kinematics.
  [T1, T2, T3] = construct_tdcr_cc([k(:).'; 10, 10, 10], z);
  P = [T1(:, 13:14); T2(:, 13:14); T3(:, 13:14)];
end
