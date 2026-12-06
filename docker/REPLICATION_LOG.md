---
venue: IROS
year: 2025
repo: bentferrari__Online-Planning-CR
url: https://github.com/bentferrari/Online-Planning-CR
commit: a30708c
paper: An Open-Source Snake Hole-Digging Inspired Safety-Critical Insertion Planning and Replanning Framework for Continuum Robots
languages: MATLAB
ros: none
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, .dockerignore, docker/octave_shims/{ga,fmincon,smoothdata}.m, docker/octave_headless/drawnow.m, docker/demo/{run_demo,ocr_points,ocr_clear,ocr_insertion_clearance,ocr_freg}.m
base_image: ubuntu:24.04
gpu_required: "no"
data: bundled
demo: "GNU Octave 8.4 runs the 4 upstream entry points unchanged (shape_optimization GA, 150-step insertion_planner GA, plot_insertion, clf_cbf_qp_main CLF-CBF-QP replanner with moving obstacle) through open ga/fmincon/smoothdata shims; prints metrics and RESULT"
run_command: docker build --progress=plain -t osrr/bentferrari__online-planning-cr:demo . && docker run --rm --cpus=3 --name osrr_onlineplancr -v $PWD/out:/out osrr/bentferrari__online-planning-cr:demo
result: partial
result_detail: "Octave+shims, all 4 entry points ran, RESULT: PASS (36 min, load 5-20). Final-config GA feasible, tip err 1.89 (sqp multistart beats it, 2.05 vs 2.56). Insertion GA: 150 steps, shape cost median 1.77 vs 24.5 for bundled CSV (lower at every step), but clips plot_insertion obstacles (min -0.97; that final shape already intersects them). Replanner: 149 QPs solved, max viol 1.9e-6, 4.0 s/step; moving-obstacle clearance -0.16 vs -1.84 offline-only. No paper numbers to compare"
fixes: MATLAB toolboxes replaced in the image by Octave shims (ga = own real-coded GA with Deb feasibility rules, fmincon = Octave sqp, smoothdata gaussian); drawnow no-op and gnuplot toolkit for headless runs; fonts-freefont-otf needed for Octave text rendering; SVG output (no Ghostscript); driver keeps state in globals because upstream scripts start with clear
image_size: 901 MB
build_minutes: 2
work_minutes: 95
date: "2026-12-06"
---

## Summary
The planar 3-section continuum-robot planner (GA final-configuration search, GA "hole-digging"
backward insertion planner, CLF-CBF-QP online replanner) runs **unchanged** under GNU Octave 8.4 in
Docker. MATLAB is not available, so the toolbox functions are replaced in the image only by small open
shims: `ga` is my own real-coded GA, `fmincon` wraps Octave `sqp`, plus `smoothdata`. The driver runs
all four upstream entry points and prints `[demo] RESULT: PASS` (36 min CPU, single-threaded, `--cpus=3`).
The substitutes solve the stated optimisation problems: every constraint is satisfied, the GA insertion
costs are lower than the authors' bundled result at every step, and sqp matched or beat an independent
random search on the active QPs. Two limits remain. The paper's numbers could not be compared because the
paper is not openly available, and the repository's bundled configurations and environments are mutually
inconsistent. Result: `partial`.

## Repository
- MATLAB only (24 .m files + 4 CSVs); needs Optimization Toolbox (`fmincon`) and Global Optimization
  Toolbox (`ga`). No Docker, no ROS, no data beyond the bundled CSVs, no neural networks.
- `offline_planner/final_configuration_planning/shape_optimization.m`: `ga` over x = [θ1 θ2 θ3 z] with
  nonlinear obstacle constraints (the "tube" environment is active; target [10,25]).
- `offline_planner/insertion_planning/insertion_planner.m`: 150 `ga` calls, matching the deployed part of
  the robot to a hard-coded final configuration [0.011928 0.47105 -0.098172]. `plot_insertion.m` animates
  the bundled `myplannertest2_15_07.csv` among 3 circular obstacles.
- `online_replanner/clf_cbf_qp_main.m`: per step, `fmincon` on min||u-u_ref||² with discrete CBF
  constraints at 9 critical points against one moving obstacle (margin 3, α=0.2), a CLF on the tip
  error (α=0.999), and |u|≤0.04.

## Steps
1. Read the code. The kinematics are plain loops and the scripts communicate through globals, so they
   look Octave-compatible apart from `ga`, `fmincon` and `smoothdata`.
2. Dockerfile on `ubuntu:24.04` with apt `octave` 8.4 and `gnuplot-nox`. Shims in `docker/octave_shims`:
   - `ga.m`: real-coded GA with population 50 (DEMO_GA_POP), 60 generations (DEMO_GA_GENS), stall
     after 20 generations, 5% elite, binary tournament, scattered crossover 0.8, shrinking Gaussian
     mutation clipped to the bounds. Nonlinear constraints use Deb's feasibility rules; MATLAB uses
     augmented-Lagrangian GA (ALGA). The default budget is smaller than MATLAB's (MATLAB: 100·nvars
     generations) to keep the run time reasonable.
   - `fmincon.m`: maps to Octave `sqp` (c≤0 → h=-c≥0, bounds, 400 iterations, tol 1e-8). Logs x, fval,
     constraint violation and time per call.
   - `smoothdata.m`: Gaussian moving average, window w (w/2 before, w/2-1 after), std w/5, shrink at the
     ends. This approximates MATLAB's kernel.
   - `octave_headless/drawnow.m`: plain `drawnow` is a no-op (no display).
3. Measured one insertion cost evaluation at about 3 ms, so 150 GA calls take about 25 min.
4. First full run crashed after the 24-min GA stage: `error: 't' undefined`. The upstream scripts start
   with `clear`, which wipes the driver's variables. Fix: keep all driver state in globals. I added
   `DEMO_INSERTION_CSV` (debug only) to reuse a computed insertion list.
5. Stage 1 cross-check: an sqp multistart on the upstream objective returned f = -4070. The term
   `0.00001/(θ1θ2θ3)` in `final_shape_fun.m` is unbounded below (f([1e-6 1e-6 -1e-6 0]) = -1e13). The
   cross-check now compares only the regular part |tip-target|+|θ|.
6. Plotting failed with `__go_axes__: ft_text_renderer: invalid bounding box`. Fix: `fonts-freefont-otf`
   (an Octave recommends that `--no-install-recommends` skipped). PNG printing via Ghostscript also
   failed. Both PNG and SVG files then silently came out empty. The cause was my `drawnow` shadow: the
   gnuplot `print` path calls `drawnow(term, file, ...)` internally. The shim now forwards calls with
   arguments to the builtin, and `pngcairo` output works (verified after the final run, see Limitations).
7. The first PASS rule for the replanner was "whole backbone never enters the obstacle", which the
   method does not guarantee: it constrains only 9 critical points. The rule now checks every QP solved,
   violation ≤1e-4, critical points outside the obstacle radius, replanned clearance better than
   offline-only, and no better feasible point found by a random search.
8. Final full run from the image (14:34-15:11 CET, load average 5-20 on the shared host).

## Result
```
[demo] 1 shape_optimization: x=[0.04473 -0.66427 0.06085 -2.90554] fval=2.5572 max c(x)=-0.014 (feasible if <=0) tip=[8.115 24.819] target=[10 25] |tip-target|=1.8941  (20.0 s, 2870 evals)
[demo] 1 reference (insertion_planner.m config, z=0): fval=17.5519 max c=-4.744 tip=[-6.689 28.675] |tip-target|=17.0887
[demo] 1 note: upstream objective is unbounded below (f([1e-6 1e-6 -1e-6 0]) = -1e+13)
[demo] 1 cross-check on regular part |tip-target|+|theta|: GA shim 2.5627 vs best 20-start sqp 2.0518 at x=[-0.24323 -0.14311 -0.04710 -3.13960]
[demo] 2 insertion_planner: 150 GA steps in 1510.7 s (10.07 s/step); shape-matching cost per step: ours median 1.767 max 5.976 | bundled myplannertest2_15_07.csv median 24.529 max 49.340; ours<=bundled in 150/150 steps
[demo] 2 step 150: ours [0.0265 0.4051 -0.0465] vs bundled [0.0119 0.4711 -0.0982] (cost 2.0046 vs 2.4495); max |theta diff| over steps 1.106 rad
[demo] 2 replay as in plot_insertion.m (3 obstacles r=2): min clearance bundled 1.610, ours -0.970; frames with clearance<0: bundled 0/141, ours 52/141 (first at frame 67)
[demo] 3 plot_insertion: 141 frames drawn
[demo] 4 clf_cbf_qp_main: 149 QP steps in 605.4 s; per-step fmincon(sqp) time mean 3.994 s max 9.002 s; exitflag>0 in 149/149; max constraint violation 1.85e-06
[demo] 4 steps where safety filter modified the offline motion (fval>1e-10): 53; max ||u_s-u_r||^2 = 1.096e-05
[demo] 4 moving obstacle clearance (r=2): replanned min -0.164 | offline-only min -1.838; critical-point min distance 2.426 (CBF margin 3); static ob3 clearance 3.026
[demo] 4 final tip error to planned final tip: 2.737 (start 28.925)
[demo] 4 check step 65: sqp fval 1.583e-08, best feasible random sample 6.678e-06
[demo] 4 check step 106: sqp fval 3.981e-08, best feasible random sample 3.981e-08
[demo] 4 check step 149: sqp fval 6.407e-06, best feasible random sample 3.906e-05
[demo] total 2188.8 s
[demo] RESULT: PASS
```
Host load average during the run was 5.2 at the start, 11-22 during it, and 14.7 at the end. All
timings are single-threaded Octave under that load.

What the numbers mean:
- **Substitutes vs the original solvers.** No MATLAB was available, so there is no direct comparison of
  objective values with MATLAB. On the same problems:
  - Stage 1: the `ga` shim returns a feasible point (max c = -0.014). An sqp multistart finds a better
    regular objective (2.05 vs 2.56), so this GA is not fully converged.
  - Stage 2: the `ga` shim's per-step insertion costs are lower than the authors' bundled CSV at all 150
    steps.
  - Stage 4: `sqp` satisfies every CLF-CBF constraint (max violation 1.9e-6) and matched or beat a
    400-sample feasible random search on 5 active QPs.
- **Insertion paths.** At step 150 our path converges to the same final shape as the bundled one (cost
  2.00 vs 2.45), but intermediate steps differ by up to 1.1 rad. The problem is highly non-unique when
  few points are deployed. The bundled CSV fits the stated cost poorly (median 24.5), so it was probably
  produced with other settings.
- **Safety margins.**
  - In the `plot_insertion.m` environment, the bundled path stays clear (min 1.61) and ours does not
    (-0.97). However, the target final shape itself intersects those obstacles (clearance -0.76), and
    the insertion cost has no obstacle term. The hard-coded final configuration also does not come from
    `shape_optimization.m`'s target: its tip is 17 away.
  - In the online replanner, the CBF keeps the 9 critical points at ≥2.43 from the moving obstacle centre
    (r = 2). The full backbone dips 0.16 into it, against 1.84 for the unfiltered offline plan.
- **Replanning time.** 4.0 s per step mean (max 9.0 s) in Octave sqp with finite differences and the
  upstream `disp(cc)` in every constraint call. This is not real-time; MATLAB fmincon timings were not
  available for comparison.
- **Outputs** (/out): `insertion_list_octave.csv`, `online_replanner_steps.csv` (per step: u, fval, max
  violation, time, clearances, tip error), `plot_insertion.png`, `online_replanner_last.png`.

## How to reproduce
```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/bentferrari__Online-Planning-CR.git
cd bentferrari__Online-Planning-CR
docker build --progress=plain -t osrr/bentferrari__online-planning-cr:demo .
docker run --rm --cpus=3 --name osrr_onlineplancr -v $PWD/out:/out osrr/bentferrari__online-planning-cr:demo
# options: -e DEMO_GA_POP=50 -e DEMO_GA_GENS=60 -e DEMO_SEED=1
# debug: -e DEMO_INSERTION_CSV=/path/insertion_list.csv (skip the 25-min insertion GA)
```
Build log and run logs are in /data/ecervera/replication_scratch/bentferrari__Online-Planning-CR
(`build*.log`, `final.log`, `out/`).

## Limitations / notes
- **Toolboxes substituted.** MATLAB Optimization and Global Optimization Toolboxes are replaced by open
  shims. The GA is not MATLAB's (different operators, smaller budget, feasibility rules instead of ALGA),
  so the stochastic results differ from MATLAB's. `smoothdata` uses an approximate Gaussian kernel.
- **No paper comparison.** The paper (IEEE, DOI 10.1109/IROS60139.2025.11247533) was not openly
  accessible (no arXiv), so no quantitative comparison with its reported numbers was possible. The only
  reference was the bundled CSV.
- **Upstream inconsistencies.**
  - The objective in `final_shape_fun.m` is unbounded below.
  - The hard-coded final configuration, the `shape_optimization.m` environment/target and the
    `plot_insertion.m` obstacles belong to different setups.
  - In `clf_cbf_mycon.m` the 7th CBF row uses the current distance `h` instead of `h1` (`h1-h-alpha*(h-3)`).
  - The CBF uses a 3-unit margin, but only 9 points are constrained.
  - The `*_ob_conf.csv` sets need segment length 40 (README); they were not replayed.
- **Figure fix verified separately.** The final full run used the image revision before the
  `drawnow`/print fix, so its two PNGs were not written there. After the fix (only `drawnow.m` and the
  print helper changed; no computation code), `plot_insertion.png` and a replanner frame were produced
  with the rebuilt image.
- Everything was CPU only. The GPU was down and is not needed.
