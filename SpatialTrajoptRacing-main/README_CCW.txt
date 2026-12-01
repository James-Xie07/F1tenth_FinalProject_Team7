Levine counter-clockwise raceline patch
======================================

Unzip the patch into your existing SpatialTrajoptRacing-main directory after
backing up any locally modified Python files.

The changes add --direction {auto,cw,ccw} to the generator CLI. Direction is
chosen from the signed enclosed area in ROS XY coordinates before fitting
or optimizing the curve. Therefore SciPy and native CMA-ES both receive a
counter-clockwise initial curve when --direction ccw is selected.

For native CMA-ES on your Ubuntu machine (requires splinepy, cma, tqdm):

python scripts/generate_f1tenth_raceline.py \
  --map maps/levine_blocked_optimization.png \
  --yaml maps/levine_blocked_optimization.yaml \
  --config config/f1tenth_config_ccw_mppi.yaml \
  --output output_cma_levine_ccw \
  --backend native \
  --direction ccw \
  --iterations 750

The included sample CSV was generated and validated using the SciPy backend
with --iterations 0 (validated initial spline, not a CMA-ES result). It uses
wheelbase=0.46 m, width=0.34 m, length=0.58 m, speed cap 3 m/s.
Geometric validity and kinematic approximation do not guarantee collision-free
tracking. Check heading at the starting pose and begin with low-speed simulation.
