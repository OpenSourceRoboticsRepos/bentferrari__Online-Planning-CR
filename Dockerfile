# Octave replication image for "An Open-Source Snake Hole-Digging Inspired Safety-Critical
# Insertion Planning and Replanning Framework for Continuum Robots" (IROS 2025).
# The upstream code is MATLAB (+ Optimization Toolbox fmincon, Global Optimization Toolbox ga).
# Here it runs UNCHANGED under GNU Octave 8.4; the missing toolbox functions are supplied by
# open shims in docker/octave_shims (ga.m, fmincon.m -> Octave sqp, smoothdata.m).
#
# Build:  docker build --progress=plain -t osrr/bentferrari__online-planning-cr:demo .
# Run:    docker run --rm --cpus=3 --name osrr_onlineplancr -v $PWD/out:/out \
#             osrr/bentferrari__online-planning-cr:demo
#   -> runs (1) final-configuration GA (shape_optimization.m), (2) offline insertion planner
#      (insertion_planner.m, GA per insertion step), (3) plot_insertion.m (headless, PNG),
#      (4) online CLF-CBF-QP replanner (clf_cbf_qp_main.m, fmincon per step); prints metrics
#      and "[demo] RESULT: PASS|FAIL". Figures/CSVs go to /out.
# Env: DEMO_INSERT_STEPS [150] number of insertion steps to re-plan (150 = full run)
#      DEMO_GA_GENS [60] GA generations per call, DEMO_GA_POP [50] GA population, DEMO_SEED [1]
FROM ubuntu:24.04
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        octave gnuplot-nox fonts-freefont-otf fonts-dejavu-core ca-certificates \
    && rm -rf /var/lib/apt/lists/*
ENV OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
COPY . /opt/ocr
WORKDIR /opt/ocr
CMD ["octave-cli", "--no-gui", "--norc", "/opt/ocr/docker/demo/run_demo.m"]
