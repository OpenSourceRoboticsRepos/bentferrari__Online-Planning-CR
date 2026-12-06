# CLAUDE.md

## What this is
MATLAB code for "An Open-Source Snake Hole-Digging Inspired Safety-Critical Insertion Planning and
Replanning Framework for Continuum Robots" (IROS 2025). It models a planar 3-section tendon-driven
continuum robot (constant curvature, each section l = 10, 50 points per section) inserted from a
base translating along y (z = insertion depth), and provides:

1. `offline_planner/final_configuration_planning/shape_optimization.m` - `ga` (Global Optimization
   Toolbox) over x = [theta1 theta2 theta3 z] minimising tip-to-target distance + bending, subject to
   nonlinear obstacle constraints in `final_shape_con.m` (tube environment active; circle/rectangle
   environments commented out).
2. `offline_planner/insertion_planning/insertion_planner.m` - "hole-digging" backward insertion: for
   each of 150 insertion steps (z = -30 + 0.2(i-1)) a `ga` call fits the deployed part of the robot to
   the final shape (`myfun_insertion.m`: point error + 20 x tangent error), with the search box
   shrinking to +-pi/15 around the previous solution. Writes `insertion_list.csv`; the authors'
   result is bundled as `myplannertest2_15_07.csv` (also `box/circle/tube_ob_conf.csv`, made with l=40).
   `plot_insertion.m` animates the bundled motions among three r=2 circular obstacles.
3. `online_replanner/clf_cbf_qp_main.m` - per insertion step a CLF-CBF safety filter
   (`fmincon`, Optimization Toolbox): min ||u - u_ref||^2 s.t. discrete CBF on 9 critical backbone
   points vs a moving obstacle (margin 3, alpha 0.2) and a CLF decrease on tip error (alpha 0.999),
   |u| <= 0.04. u_ref = differences of the smoothed offline plan.

Kinematics files (`construct_tdcr_cc.m`, `trans_mat_cc*.m`, `coupletransformations.m`,
`plot_tdcr_cc.m`) are duplicated identically in all three folders. Scripts communicate through
globals; they start with `clear`.

## Build / run (no MATLAB)
Upstream needs MATLAB + Optimization Toolbox + Global Optimization Toolbox. The replication runs the
scripts unchanged in GNU Octave 8.4 with open shims:
- `docker/octave_shims/ga.m` - real-coded GA, Deb feasibility rules for nonlinear constraints
  (env DEMO_GA_POP [50], DEMO_GA_GENS [60]).
- `docker/octave_shims/fmincon.m` - wraps Octave `sqp`.
- `docker/octave_shims/smoothdata.m` - gaussian moving average (w/5 std, shrink ends).
- `docker/octave_headless/drawnow.m` - no-op (headless; figures printed to PNG).
- `docker/demo/run_demo.m` - runs the 4 entry points, computes metrics (costs vs bundled CSV,
  obstacle clearance, constraint violation, solve times), prints `[demo] RESULT: PASS|FAIL`.

## Docker
```
docker build --progress=plain -t osrr/bentferrari__online-planning-cr:demo .
docker run --rm --cpus=3 --name osrr_onlineplancr -v $PWD/out:/out osrr/bentferrari__online-planning-cr:demo
```
CPU only, single-threaded, ~25 min (dominated by the 150 GA calls of the insertion planner).
Outputs in /out: insertion_list_octave.csv, plot_insertion.png, online_replanner_last.png,
online_replanner_steps.csv.
