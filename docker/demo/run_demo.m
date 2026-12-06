% Headless replication driver: runs the four upstream MATLAB entry points unchanged under Octave.
1;
global DEMO OCR_SHIMLOG
addpath('/opt/ocr/docker/octave_shims'); addpath('/opt/ocr/docker/octave_headless'); addpath('/opt/ocr/docker/demo');
graphics_toolkit('gnuplot'); set(0, 'defaultfigurevisible', 'off');
DEMO = struct(); DEMO.root = '/opt/ocr';
DEMO.out = '/out'; if ~exist(DEMO.out, 'dir'), DEMO.out = '/tmp/out'; mkdir(DEMO.out); end
s = getenv('DEMO_SEED'); if isempty(s), s = '1'; end
rand('twister', str2double(s)); randn('twister', str2double(s));
DEMO.pass = true; DEMO.t0 = tic;
printf('[demo] Octave %s, seed %s, GA pop %s gens %s (empty = defaults 50/60)\n', version, s, getenv('DEMO_GA_POP'), getenv('DEMO_GA_GENS'));
warning('off', 'all');

%% ---------- 1. final configuration planning (ga with nonlinear constraints) ----------
cd([DEMO.root '/offline_planner/final_configuration_planning']);
OCR_SHIMLOG = []; t = tic;
txt = evalc('shape_optimization');
global target
[cc, ~] = final_shape_con(x);
[~, ~, ~, tip] = construct_tdcr_cc([x(1:3) / 10; 10 10 10], x(4));
printf('[demo] 1 shape_optimization: x=[%s] fval=%.4f max c(x)=%.3f (feasible if <=0) tip=[%.3f %.3f] target=[%g %g] |tip-target|=%.4f  (%.1f s, %d evals)\n', ...
       num2str(x, '%.5f '), fval, max(cc), tip, target, norm(tip - target), toc(t), OCR_SHIMLOG(end).nev);
xp = [0.011928 0.47105 -0.098172 0];   % configuration hard-coded in insertion_planner.m
evalc('fp = final_shape_fun(xp);'); [cp, ~] = final_shape_con(xp);
[~, ~, ~, tipp] = construct_tdcr_cc([xp(1:3) / 10; 10 10 10], 0);
printf('[demo] 1 reference (insertion_planner.m config, z=0): fval=%.4f max c=%.3f tip=[%.3f %.3f] |tip-target|=%.4f\n', fp, max(cp), tipp, norm(tipp - target));
% Independent cross-check of the GA substitute: the upstream objective contains 1e-5/(th1*th2*th3),
% which is unbounded below as any theta -> 0 with the right sign, so a gradient solver dives into
% that singularity. Compare instead on the regular part freg = |tip-target| + |theta| (20-start sqp).
freg = @(v) ocr_freg(v, target);
bestq = Inf; xq = []; lb1 = [-pi/2 -pi/2 -pi/2 -20]; ub1 = -lb1;
for r = 1:20
  x0 = lb1 + rand(1, 4) .* (ub1 - lb1);
  try
    [xs, fs] = sqp(x0(:), @(v) freg(v.'), [], @(v) -final_shape_con(v.'), lb1(:), ub1(:), 200);
    [cs, ~] = final_shape_con(xs.');
    if max(cs) <= 1e-6 && fs < bestq, bestq = fs; xq = xs.'; end
  end
end
evalc('fsing = final_shape_fun([1e-6 1e-6 -1e-6 0]);');
printf('[demo] 1 note: upstream objective is unbounded below (f([1e-6 1e-6 -1e-6 0]) = %.3g)\n', fsing);
printf('[demo] 1 cross-check on regular part |tip-target|+|theta|: GA shim %.4f vs best 20-start sqp %.4f at x=[%s]\n', freg(x), bestq, num2str(xq, '%.5f '));
DEMO.s1 = struct('x', x, 'fval', fval, 'maxc', max(cc), 'tiperr', norm(tip - target), 'fref', fp);
if max(cc) > 0, DEMO.pass = false; printf('[demo] 1 FAIL: infeasible\n'); end

%% ---------- 2. insertion planning (150 ga calls, backward shape following) ----------
cd([DEMO.root '/offline_planner/insertion_planning']);
OCR_SHIMLOG = []; DEMO.t = tic;
if isempty(getenv('DEMO_INSERTION_CSV'))
  txt = evalc('insertion_planner');
else   % debugging only: reuse a previously computed insertion_list.csv
  copyfile(getenv('DEMO_INSERTION_CSV'), 'insertion_list.csv'); x_list = csvread('insertion_list.csv');
  l = 10; [T1_cc, T2_cc, T3c_cc] = construct_tdcr_cc([[0.011928 0.47105 -0.098172] / l; l, l, l], 0);
  fs = [T1_cc; T2_cc; T3c_cc]; final_shape_x = fs(:, 13); final_shape_y = fs(:, 14);
  printf('[demo] 2 NOTE: insertion GA skipped, reusing %s\n', getenv('DEMO_INSERTION_CSV'));
end
global DEMO OCR_SHIMLOG i z target_shape_x target_shape_y
DEMO.s2time = toc(DEMO.t); DEMO.s2log = OCR_SHIMLOG;
ref = csvread('myplannertest2_15_07.csv'); ours = x_list;
copyfile('insertion_list.csv', [DEMO.out '/insertion_list_octave.csv']);
fo = zeros(150, 1); fr = fo;
for ii = 1:150
  i = ii; z = -30 + 0.2 * (ii - 1);
  target_shape_x = final_shape_x(1:ii); target_shape_y = final_shape_y(1:ii);
  fo(ii) = myfun_insertion(ours(ii, :)); fr(ii) = myfun_insertion(ref(ii, :));
end
DEMO.fo = fo; DEMO.fr = fr;
printf('[demo] 2 insertion_planner: 150 GA steps in %.1f s (%.2f s/step); shape-matching cost per step: ours median %.3f max %.3f | bundled myplannertest2_15_07.csv median %.3f max %.3f; ours<=bundled in %d/150 steps\n', ...
       DEMO.s2time, DEMO.s2time / 150, median(fo), max(fo), median(fr), max(fr), sum(fo <= fr + 1e-9));
printf('[demo] 2 step 150: ours [%s] vs bundled [%s] (cost %.4f vs %.4f); max |theta diff| over steps %.3f rad\n', ...
       num2str(ours(150, :), '%.4f '), num2str(ref(150, :), '%.4f '), fo(150), fr(150), max(abs(ours(:) - ref(:))));
[d_ref, lr] = ocr_insertion_clearance(ref); [d_our, lo] = ocr_insertion_clearance(ours);
printf('[demo] 2 replay as in plot_insertion.m (3 obstacles r=2): min clearance bundled %.3f, ours %.3f; frames with clearance<0: bundled %d/141, ours %d/141 (first at frame %d)\n', ...
       d_ref, d_our, sum(lr < 0), sum(lo < 0), 9 + find([lo; -1] < 0, 1));
DEMO.s2 = struct('d_ref', d_ref, 'd_our', d_our);
if median(fo) > 2 * median(fr) + 0.5, DEMO.pass = false; printf('[demo] 2 FAIL: GA substitute much worse than bundled\n'); end

%% ---------- 3. plot_insertion.m (bundled motions), headless ----------
cd([DEMO.root '/offline_planner/insertion_planning']);
txt = evalc('plot_insertion');
global DEMO OCR_SHIMLOG
ocr_print([DEMO.out '/plot_insertion.png']); close all;
printf('[demo] 3 plot_insertion: %d frames drawn, figure -> %s/plot_insertion.png\n', 141, DEMO.out);

%% ---------- 4. online replanner (CLF-CBF-QP, fmincon per step, moving obstacle) ----------
cd([DEMO.root '/online_replanner']);
OCR_SHIMLOG = []; DEMO.t = tic;
txt = evalc('clf_cbf_qp_main');
global DEMO OCR_SHIMLOG
DEMO.s4time = toc(DEMO.t);
ocr_print([DEMO.out '/online_replanner_last.png']); close all;
L = OCR_SHIMLOG; n = numel(L);
dks = vertcat(L.x); tt = [L.time]; ef = [L.exitflag]; mc = [L.maxc]; fv = [L.fval];
ksafe = k0 + cumsum(dks, 1); koff = k_list(2:end, :);
dS = zeros(n, 1); dO = dS; dC = dS; dS3 = dS; e = dS;
for ii = 1:n
  zz = -30 + 0.2 * (ii - 1); ob = [-2 + 0.03 * ii, 15];
  P = ocr_points(ksafe(ii, :), zz); Q = ocr_points(koff(ii, :), zz);
  dS(ii) = ocr_clear(P, ob, 2); dO(ii) = ocr_clear(Q, ob, 2);
  dC(ii) = ocr_clear(P([1 25 50 51 75 100 101 125 150], :), ob, 0);  % CBF uses critical points, h = d - 3
  dS3(ii) = ocr_clear(P, [8 10], 2);
  e(ii) = norm(P(end, :) - tip_final);
end
csvwrite([DEMO.out '/online_replanner_steps.csv'], [(1:n)', dks, fv(:), mc(:), tt(:), dS, dO, e]);
printf('[demo] 4 clf_cbf_qp_main: %d QP steps in %.1f s; per-step fmincon(sqp) time mean %.3f s max %.3f s; exitflag>0 in %d/%d; max constraint violation %.2e\n', ...
       n, DEMO.s4time, mean(tt), max(tt), sum(ef > 0), n, max(mc));
printf('[demo] 4 steps where safety filter modified the offline motion (fval>1e-10): %d; max ||u_s-u_r||^2 = %.3e\n', sum(fv > 1e-10), max(fv));
printf('[demo] 4 moving obstacle clearance (r=2): replanned min %.3f | offline-only min %.3f; critical-point min distance %.3f (CBF margin 3); static ob3 clearance %.3f\n', ...
       min(dS), min(dO), min(dC), min(dS3));
printf('[demo] 4 final tip error to planned final tip: %.3f (start %.3f)\n', e(end), e(1));
% Independent check that sqp solved the same QPs: random search around the solution on active steps.
act = find(fv > 1e-10); act = act(round(linspace(1, numel(act), min(5, numel(act)))));
global d_k k_last z ob1
worse = 0;
for ii = act(:).'
  if ii > 1, k_last = k0 + sum(dks(1:ii - 1, :), 1); else, k_last = k0; end
  z = -30 + 0.2 * (ii - 1); ob1 = [-2 + 0.03 * ii, 15]; d_k = d_k_list(ii, :);
  best = Inf;
  for s = 1:400
    xx = min(max(dks(ii, :) + 0.01 * randn(1, 3) .* (s > 1), -0.04), 0.04);
    evalc('[c1, ~] = clf_cbf_mycon(xx);');
    if all(c1 <= 0), best = min(best, clf_cbf_objective_fun(xx)); end
  end
  if best < fv(ii) - 1e-8, worse = worse + 1; end
  printf('[demo] 4 check step %d: sqp fval %.3e, best feasible random sample %.3e\n', ii, fv(ii), best);
end
DEMO.s4 = struct('n', n, 'dS', min(dS), 'dO', min(dO), 'mc', max(mc), 'tmean', mean(tt));
% PASS criteria (what the method constrains): every QP solved, constraints satisfied to 1e-4,
% the 9 CBF critical points never enter the r=2 obstacle, replanned clearance better than offline-only,
% and no better feasible point found by the random check. (Full-backbone clearance is reported only.)
if any(ef <= 0) || max(mc) > 1e-4 || min(dC) <= 2 || min(dS) <= min(dO) || worse > 0, DEMO.pass = false; printf('[demo] 4 FAIL\n'); end

printf('[demo] total %.1f s\n', toc(DEMO.t0));
if DEMO.pass, printf('[demo] RESULT: PASS\n'); else, printf('[demo] RESULT: FAIL\n'); exit(1); end
