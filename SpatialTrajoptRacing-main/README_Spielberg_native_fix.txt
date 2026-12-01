Spielberg CCW CMA-ES optimizer repair
=====================================

Files in this archive
---------------------
spatial_trajopt_racing/f1tenth_pipeline.py
scripts/generate_f1tenth_raceline.py

No existing map or YAML config file is replaced.

What changed
------------
1. Native NURBS gets a full geometric safety check BEFORE CMA-ES.
   If the new NURBS leaves the racing corridor, the run switches to a
   verified periodic-cubic-spline offset CMA-ES search instead of spending
   all iterations on the 1e9 penalty plateau.
2. Candidate trajectories are never exported unless they pass the full
   footprint, curvature, speed, acceleration and braking checks.
3. The new explicit --backend cma-offset runs CMA-ES directly from the
   validated periodic centerline (no splinepy NURBS conversion).
4. CFA offset parameters configurable (optional) in `optim`:
     offset_anchor_spacing_m: 10.0
     offset_max_m: 0.18
     offset_sigma_m: 0.045
     offset_patience: 35
     offset_min_improvement_s: 0.01
5. validation.json now reports backend_actual and optimization details.
6. Added bounds for numerical trajectory and footprint sampling to avoid
   pathological memory allocations.

Installation (after downloading ZIP to ~/Downloads)
---------------------------------------------------
cd /home/zhenbang/sim_ws/src/SpatialTrajoptRacing_F1TENTH_implemented/SpatialTrajoptRacing-main
cp spatial_trajopt_racing/f1tenth_pipeline.py spatial_trajopt_racing/f1tenth_pipeline.py.bak
cp scripts/generate_f1tenth_raceline.py scripts/generate_f1tenth_raceline.py.bak
unzip -o ~/Downloads/Spielberg_native_cma_fix.zip -d .
source .venv_raceline/bin/activate

Recommended first test with real CMA-ES:
--------------------------------------
python scripts/generate_f1tenth_raceline.py \
  --map maps/Spielberg.png \
  --yaml maps/Spielberg.yaml \
  --config config/f1tenth_config_ccw_mppi.yaml \
  --output output_spielberg_ccw_fixed \
  --backend cma-offset \
  --direction ccw \
  --iterations 30

Alternatively, the original command with --backend native still works.
If the 30-control-point NURBS seed is unsafe, it logs the fallback to
CMA periodic offsets. This is an explicit method change, not native NURBS.

Output:
  output_spielberg_ccw_fixed/raceline.csv
  output_spielberg_ccw_fixed/raceline.png
  output_spielberg_ccw_fixed/validation.json

Validation performed here:
- Actual Spielberg.png + Spielberg.yaml
- Actual CMA library from the uploaded project's Python environment
- 20 CMA generations, real optimizer
- CCW, PASS all available geometry/speed checks
- 6800 waypoints, lap 114.095 sec at <=3.0 m/s, 0.432m min sampled clearance
- Original unit suite: 17 passed, 2 skipped (splinepy native API not
  executable in current runtime due Python ABI mismatch)

Cautions:
- This is a locally optimal candidate under the project's simplified vehicle
  and speed models, NOT a guaranteed globally fastest or real-car-safe line.
- Verify local config values: uploaded config uses wheelbase=0.46m while
  the user's most recent terminal log reported a different curvature limit.
- Pure NURBS CMA optimization cannot be end-to-end tested in this runtime.
